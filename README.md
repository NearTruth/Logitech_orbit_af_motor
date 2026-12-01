# Logitech Orbit AF movement

`orbit_move.py` controls the pan and tilt motors of a Logitech QuickCam Orbit/Sphere AF (`046d:0994`) on Windows. It uses the Python standard library and the local `usbipd-win` service.

## Setup

Install Python 3.10 or later and `usbipd-win`. Plug in the camera and close any app using it. [Install usbipd-win](https://github.com/dorssel/usbipd-win#how-to-install)

Run `usbipd list` and find `046d:0994`. If it shows **Not shared**, run this once in an administrator terminal, then run `usbipd list` again to confirm it shows **Shared**.

```powershell
usbipd bind --hardware-id 046d:0994
```

## Move the camera

From the folder containing `orbit_move.py`, start an interactive session.

```powershell
py orbit_move.py
```

At the `orbit>` prompt, enter two whole numbers in degrees, pan first and tilt second. `5 -3` requests +5° pan and −3° tilt. Use `0` to leave one axis in place. Each move allows up to 90° per axis. Enter `quit` to release the camera so other Windows apps can use it again.

For a single move, pass the angles on the command line.

```powershell
py orbit_move.py 5 -3
```

If more than one Orbit AF is shared, select yours with `py orbit_move.py --busid 2-6`. Replace `2-6` with your camera's current bus ID from `usbipd list`.
