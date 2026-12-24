# Shot Lab

Film your shots in slow-mo, send the video from your phone, get how consistent the shooter is.

## Set up once
1. Install Python 3.9 or newer on the computer.
2. In this folder: `pip install -r requirements.txt`
3. Deploy the robot code (Teleop saves the shot log this reads).
   The first time, use the normal Run button in Android Studio, not `deploySloth`: the robot only adds the page Shot
   Lab reads from when its app starts. After that, `deploySloth` is fine.

## Every time
1. Connect the computer **and** the phone to the robot's WiFi.
2. Run `python shotlab.py`. If the computer asks about the firewall, allow it.
3. Prop the phone 6-8 ft to the side, level and square to the shot. Use 240 fps slow-mo and lots of light. A little
   hand shake gets corrected, but a tripod is better. Avoid bright windows behind the ball.
   Leave the ball's path clear, with nothing yellow or blue moving behind it.
4. Run teleop and shoot 5 or more balls, with **uneven gaps** between them. That pattern is how the video gets
   matched to the robot, so keep the robot still and film every shot in one clip.
5. Press **Stop** on the driver station. That saves the log.
6. Scan the code on the computer with the phone and pick the video. Results show up on both.

## Reading it
- **± %** is the shot-to-shot spread in exit speed (one standard deviation). Lower is better.
- **Landing ±** estimates how much shots spread short/long at goal height, with a rough guess for drag.
- A side view can't see left/right misses.
- **Gravity check** should be near 425 in/s² (386 plus drag). If it's far off, check the ball size and phone angle.

Set the exact ball diameters under Settings. A wrong size shifts every speed by the same percent.

## Problems
- **Page won't open on the phone:** both need the robot's WiFi. Turn off mobile data if the phone keeps leaving it.
- **Robot not found:** `python shotlab.py --robot <address>`, or open `http://192.168.43.1:8080/shotlog` in a browser,
  save it, and use "Use a log file".
- **Videos** are kept in `data/`. Delete that folder any time to free up space.

Tests: `python -m unittest`
