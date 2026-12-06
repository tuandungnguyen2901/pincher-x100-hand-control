# PincherX-100 ROS 2 environment

Works on Windows, macOS (both Intel and Apple Silicon) and Linux.

## 1. Install Docker
- **Windows 10/11:** Docker Desktop (use the WSL 2 backend). For best speed, clone this
  folder inside your WSL home (e.g. `\\wsl$\Ubuntu\home\<you>`), not under `C:\`.
- **macOS:** Docker Desktop. In Settings -> Resources give it at least 8 GB of memory.
- **Linux:** Docker Engine + the Compose plugin.

## 2. Build and start (first build takes ~15–30 min)
From this folder:
```
docker compose up -d --build
```

## 3. Open the desktop
Go to **http://localhost:6080** in your browser and click *Connect*.
Open a terminal from the desktop and try:
```
ros2 launch interbotix_xsarm_descriptions xsarm_description.launch.py robot_model:=px100 use_joint_pub_gui:=true
```

Your code goes in the `me5250_ws` folder next to this README. It appears in the
container at `/root/me5250_ws` and stays on your computer.

## Everyday use
- Stop: `docker compose stop`   Start again: `docker compose start`
- Terminal without the browser: `docker compose exec px100 bash`

## Connecting the real robot (U2D2 USB)
- **Linux:** uncomment the `devices:` lines in `docker-compose.yml`, then `docker compose up -d`.
- **Windows:** install usbipd-win, then in an admin PowerShell:
  `usbipd list`, `usbipd bind --busid <id>`, `usbipd attach --wsl --busid <id>`.
  Uncomment the `devices:` lines and restart the container.
- **macOS:** Docker on Mac cannot pass USB devices to containers. Use simulation on
  your Mac and the lab machines for hardware.
