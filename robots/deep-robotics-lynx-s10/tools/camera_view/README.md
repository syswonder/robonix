# Lynx camera web page

Reads the Lynx's four RTSP cameras through ffmpeg and shows the latest frame and battery level in a browser. It updates one frame per second by default; you can switch between front, back, left and right views and adjust image quality and the refresh interval from 0.1 to 5 seconds. Requires Python 3, ffmpeg and ffprobe; it does not need ROS or navigation services.

Start from the robot repository root `robots/deep-robotics-lynx-s10` on the Lynx:

```bash
bash tools/camera_view/start.sh
```

Forward the camera web page from a computer:

```bash
ssh -p 6003 -N -L 8080:127.0.0.1:8080 nvidia@svr.gddg08.top
```

Open `http://127.0.0.1:8080` in a browser. The service listens only on the robot's loopback address by default and is accessed through the tunnel. To view navigation and cameras at the same time, add `-L 50110:127.0.0.1:50108` to the same SSH command.

Camera addresses are in `config.json`: front video4, back video0, left video2, right video6; the default host is `10.21.33.103:8554`. Use `CAMERA_CONFIG=/actual/path/config.json` to specify another config. Each view can be retried by clicking; when that stream does not respond, a specific error is shown. Image quality settings apply only to the current process.

To run it persistently use `lynx-camera.service`; first change `WorkingDirectory` and `ExecStart` in it to the actual workspace location, then install:

```bash
mkdir -p ~/.config/systemd/user
cp tools/camera_view/lynx-camera.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now lynx-camera.service
```

## Orbbec two-stream preview

The configuration also provides a "depth color" and a "depth map" preview. These two only subscribe to ROS Image topics in the navigation domain; they do not open another USB device or send chassis commands. Depth pseudocolor shows 0.2-3 m, with zero depth shown in black; a visible preview does not mean the camera has passed navigation obstacle-detection validation.

The systemd unit already sets the ROS environment and domain 80. When running manually, first source `/opt/ros/humble/setup.bash` and explicitly set `ROS_DOMAIN_ID=80`, then start the viewer. The camera primitive in the navigation stack must be running and publishing RGB/depth topics; starting only this web page cannot make the camera produce images.

RGB and depth each use an independent ROS executor, avoiding contention on the global executor when multiple HTTP requests subscribe concurrently. The image display quality converts ffmpeg's qscale to OpenCV's JPEG quality; the two scales run in opposite directions.
