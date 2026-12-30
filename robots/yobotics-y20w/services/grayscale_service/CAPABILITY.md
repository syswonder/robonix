# Grayscale Camera Display Service

This service consumes the RGB stream provided by a Robonix camera primitive.

It converts every incoming RGB frame into a grayscale OpenCV image.

Use the `robonix/service/grayscale/display` tool:

- `enable=true`: open and continuously update the grayscale camera window.
- `enable=false`: close the grayscale camera window.

This tool should be selected when the user asks to display, show, open, start, stop or close the real-time grayscale camera image.
