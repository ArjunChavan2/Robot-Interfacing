# Robot-Interfacing

Interfaces between a robot publish-subscribe runtime (newline-delimited JSON rosbridge protocol on
`127.0.0.1:9095`) and real robots.

Source material: the course Drive folder for this work (the MBot Bridge websocket spec, the MBot Omni
mesh, the instructor prompt for the rosbridge and MBot Bridge extensions, and the RX200 driver zip).

| Part | Status |
|---|---|
| `rx200_driver/` | Instructor-supplied standalone driver for a Trossen/Interbotix RX200 arm (stdlib Python, DYNAMIXEL Protocol 2.0 over a U2D2). Included unmodified. See its README. |
| MBot Omni navigation over the MBot Bridge websocket | Built in the A* project repo (`src/mbot_bridge.py`, `launch_mbot_docker.bash`); not moved here yet |
| RX200 rosbridge client, RX200 and MBot URDFs | Not started |
