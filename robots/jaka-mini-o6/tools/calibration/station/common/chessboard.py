# Description: chessboard detection and camera intrinsics solving (ported from agilex common/chessboard.py; pure OpenCV, no hardware).
#
# Capture is handled by each app (click in the browser to save one image); this module only computes.
import cv2
import numpy as np


def detect_chessboard_points(color_image: np.ndarray, pattern_size: tuple[int, int]) -> np.ndarray | None:
    """Detect chessboard inner corners and refine to subpixel; return None when no complete board is found."""
    gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, pattern_size, None)
    if not found or corners is None:
        return None
    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.001,
    )
    refined_corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    return refined_corners.reshape(-1, 2).astype(np.float32)


def make_object_points(pattern_size: tuple[int, int], square_size: float) -> np.ndarray:
    """Theoretical chessboard corner coordinates in the board frame (a planar point grid at z=0).

    square_size only scales the solved board poses (each image's tvec): scaling all object points by s leaves
    K/D identical and only scales tvec by s. So a wrong square size does not affect intrinsics calibration;
    it only matters when measuring real distances with the camera.
    """
    cols, rows = pattern_size
    points = []
    for row in range(rows):
        for col in range(cols):
            points.append([col * square_size, row * square_size, 0.0])
    return np.array(points, dtype=np.float32)


def calibrate_from_images(image_paths: list[str], pattern_size: tuple[int, int],
                          square_size: float = 1.0) -> tuple[np.ndarray, np.ndarray, float]:
    """Solve intrinsics from captured images.

    Returns:
        (camera matrix K, distortion coefficients D, overall reprojection error RMS in pixels).

    Raises:
        RuntimeError: fewer than 3 valid images.
    """
    objp = make_object_points(pattern_size, square_size)
    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    image_size: tuple[int, int] | None = None

    for image_path in image_paths:
        image = cv2.imread(str(image_path))
        if image is None:
            print(f"cannot read image: {image_path}, skipped")
            continue
        corners = detect_chessboard_points(image, pattern_size)
        if corners is None:
            print(f"no complete chessboard detected in image {image_path}, skipped")
            continue
        object_points.append(objp)
        image_points.append(corners)
        image_size = (image.shape[1], image.shape[0])

    if image_size is None or len(object_points) < 3:
        raise RuntimeError("not enough valid calibration images; need at least 3 images with a detected chessboard")

    # Do these photos constrain the focal length? If not, pin it so the reported values stay stable
    scan_rms = [r for _, r in _focal_rms_scan(object_points, image_points, image_size)]
    free_focal = max(scan_rms) - min(scan_rms) >= 0.05
    camera_matrix, dist_coeffs, rms = _calibrate_robust(object_points, image_points,
                                                        image_size, free_focal)
    return camera_matrix, dist_coeffs, float(rms)


def _calibrate_robust(object_points: list, image_points: list, image_size: tuple[int, int],
                      free_focal: bool = True) -> tuple[np.ndarray, np.ndarray, float]:
    """Two-stage intrinsics solve: first solve with a "normal lens" initial guess, then refine from it.

    Why not cv2.calibrateCamera(K=None) directly: focal length and distortion have an equivalence trap —
    "huge focal + huge distortion" and "normal focal + small distortion" give nearly identical reprojection
    error on the same photos (measured 0.612 vs 0.623 px, only a few pixels apart on screen). Starting without
    an initial guess falls into the first trap: fx can be off by 10x while the error still looks good. Stage 1 uses
    fx=fy=max(w,h), centered principal point, releasing only k1/k2, to bring the solution back to the normal branch;
    stage 2 releases all parameters to refine; if refinement drifts (focal out of a sane range or error worsens),
    fall back to start-1's result.

    When free_focal=False (photos cannot constrain focal length), skip stage 2's focal freedom: it is equally
    accurate either way, and pinning it is easier to justify than letting it drift to an equivalent solution.
    """
    w, h = image_size
    guess = np.array([[max(w, h), 0.0, w / 2.0],
                      [0.0, max(w, h), h / 2.0],
                      [0.0, 0.0, 1.0]], dtype=np.float64)
    stage1_flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT
                    | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3)
    rms1, K1, D1, _, _ = cv2.calibrateCamera(object_points, image_points, image_size,
                                             guess.copy(), None, flags=stage1_flags)
    if free_focal:
        rms2, K2, D2, _, _ = cv2.calibrateCamera(object_points, image_points, image_size,
                                                 K1.copy(), D1.copy(),
                                                 flags=cv2.CALIB_USE_INTRINSIC_GUESS)
        # Accept only within a meaningful range around the initial guess: drifting far means it was never constrained; fall back to the pinned-focal version
        if 0.6 * K1[0][0] <= K2[0][0] <= 1.6 * K1[0][0] and rms2 <= rms1 * 1.05:
            return K2, D2, float(rms2)
    stage2b_flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH)
    rms3, K3, D3, _, _ = cv2.calibrateCamera(object_points, image_points, image_size,
                                             K1.copy(), D1.copy(), flags=stage2b_flags)
    return K3, D3, float(rms3)


def _collect_corners(image_paths: list[str], pattern_size: tuple[int, int]):
    """Collect each image's detected corners into (object points, image points, image size)."""
    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    size: tuple[int, int] | None = None
    for path in image_paths:
        image = cv2.imread(str(path))
        if image is None:
            continue
        corners = detect_chessboard_points(image, pattern_size)
        if corners is None:
            continue
        object_points.append(make_object_points(pattern_size, 1.0))
        image_points.append(corners)
        size = (image.shape[1], image.shape[0])
    return object_points, image_points, size


def _focal_rms_scan(object_points, image_points, size) -> list[tuple[float, float]]:
    """Solve once per fixed focal value and return [(fx, RMS)].

    Focal length and distortion trade off against each other: when the board is small in frame and poses are
    monotonous, two parameter sets with 10x different fx are nearly equally accurate on the same photos
    (measured 0.543~0.554 px). If error does not change with focal length, these photos cannot constrain it.
    """
    w, h = size
    out: list[tuple[float, float]] = []
    for f in (0.5 * w, 0.75 * w, w, 1.5 * w, 2.5 * w, 4 * w):
        guess = np.array([[f, 0.0, w / 2.0], [0.0, f, h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH
                 | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST)
        rms, *_ = cv2.calibrateCamera(object_points, image_points, size, guess, None, flags=flags)
        out.append((float(f), float(rms)))
    return out


def focal_uncertainty_warning(image_paths: list[str], pattern_size: tuple[int, int]) -> str | None:
    """Do these photos constrain focal length — measure by pinning focal across a sweep and checking if error changes."""
    object_points, image_points, size = _collect_corners(image_paths, pattern_size)
    if size is None or len(object_points) < 5:
        return None
    scan = _focal_rms_scan(object_points, image_points, size)
    rms_values = [r for _, r in scan]
    lo, hi = min(rms_values), max(rms_values)
    if hi - lo >= 0.05:
        return None
    f_lo, f_hi = scan[0][0], scan[-1][0]
    return (f"⚠️ These photos cannot constrain focal length: pinning fx anywhere in {f_lo:.0f}~{f_hi:.0f} ({f_hi / f_lo:.0f}x range) "
            f"keeps reprojection error within {lo:.3f}~{hi:.3f} px — distortion compensates for focal length, so the reported value is one of many equivalent solutions. "
            "Reshoot: bring the board closer (cover >1/4 of the frame), tilt noticeably ±20~30° each shot, vary distance, capture 15+ images, then solve.")


def compute_per_view_errors(image_paths: list[str], pattern_size: tuple[int, int],
                            camera_matrix: np.ndarray, dist_coeffs: np.ndarray) -> list[float]:
    """Per-image reprojection error (pixels) to see which images drag the result down."""
    objp = make_object_points(pattern_size, 1.0)  # error is independent of the real square size
    errors: list[float] = []
    for image_path in image_paths:
        image = cv2.imread(str(image_path))
        if image is None:
            continue
        corners = detect_chessboard_points(image, pattern_size)
        if corners is None:
            continue
        found, rvec, tvec = cv2.solvePnP(objp, corners, camera_matrix, dist_coeffs)
        if not found:
            continue
        projected, _ = cv2.projectPoints(objp, rvec, tvec, camera_matrix, dist_coeffs)
        difference = corners.reshape(-1, 2) - projected.reshape(-1, 2)
        error = np.sqrt(np.mean(np.sum(difference**2, axis=1)))
        errors.append(float(error))
    return errors
