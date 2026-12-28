# Go2 telemetry dashboard

[Chinese reference and full configuration](README-zh.md)

The `go2_dashboard` service registers `robonix/service/telemetry/dashboard` with Atlas. The shared `robonix/lifecycle/driver` manages a local HTTP process. Open [the dashboard](http://127.0.0.1:8092/) after initialization. The page shows camera previews, scan or point cloud, map, odometry, pose and task status. The static Mandarin page ships with the provider.

## Use the service

The default and Jetson manifests configure the service. For a standalone provider, prepare the Robonix SDK and ROS environment, then run `bash scripts/build.sh` and `bash scripts/start.sh` from this directory. Atlas initialization starts the HTTP child. Stop that provider with `bash scripts/stop.sh`.

| Endpoint                                                                       | Purpose                                                                                   |
| ------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------- |
| `GET /healthz` and `GET /api/status`                                           | Check HTTP, the ROS observer and the latest bounded snapshot                              |
| `GET /api/camera.jpg` and `GET /api/cameras/{go2,d435i-color,d435i-depth}.jpg` | Inspect camera and depth previews                                                         |
| `GET /api/map.png`                                                             | Fetch the map. Use the status sequence to detect a changed image                          |
| `GET /api/initial-pose`                                                        | Inspect the saved seed and map generation                                                 |
| `POST /api/initial-pose/restore` and `POST /api/initial-pose/reset`            | Restore an eligible localization seed or archive the sidecar for the confirmed generation |
| `GET /api/semantic-task` and `POST /api/semantic-task`                         | Read or replace the displayed task state                                                  |
| `GET /api/voice` and `POST /api/voice`                                         | Inspect voice status or submit one authorized WAV sample                                  |

## Browser voice

Voice input is disabled by default. `POST /api/voice` returns 404 in that state. With `GO2_DASHBOARD_BROWSER_VOICE_ENABLED=1` and the audio bridge configured, the same-origin handler validates a bounded mono PCM WAV and forwards it in memory to Liaison. Speech and Pilot handle the transcript and intent. Preview mode rejects an executable Pilot response. Keep the service and audio bridge on loopback.

Run `python3 -m unittest discover -s tests -v` with FastAPI and HTTPX available to include browser voice checks. The tests use offline fixtures.
