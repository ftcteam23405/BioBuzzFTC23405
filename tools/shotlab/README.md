# Shot Lab

Film your shots in slow-mo, send the video from your phone, get how consistent the shooter is.

## Set up once
1. Install Python 3.9 or newer on the computer.
2. In this folder: `pip install -r requirements.txt`
3. Deploy the robot code (Teleop and ShooterTester save the shot log this reads).
   The first time, use the normal Run button in Android Studio, not `deploySloth`: the robot only adds the page Shot
   Lab reads from when its app starts. After that, `deploySloth` is fine.

## Every time
1. Connect the computer **and** the phone to the robot's WiFi.
2. Run `python shotlab.py`. If the computer asks about the firewall, allow it.
3. Prop the phone 6-8 ft to the side, level and square to the shot. Use 240 fps slow-mo and lots of light. A little
   hand shake gets corrected, but a tripod is better. Avoid bright windows behind the ball.
   Leave the ball's path clear, with nothing yellow or blue moving behind it.
4. Run Teleop or ShooterTester and shoot 5 or more balls, with **uneven gaps** between them. That pattern is how the
   video gets matched to the robot, so keep the robot still and film every shot in one clip.
5. Press **Stop** on the driver station. That saves the log.
6. Scan the code on the computer with the phone and pick the video. Results show up on both.

## Videos from an iPhone copy over by themselves
Film with any app that saves to Photos, and the video shows up in Shot Lab. Nothing is installed on the iPhone.

Once:
1. On Windows, install Apple's **Apple Devices** app from the Microsoft Store and open it.
2. Plug the iPhone in with a USB cable, unlock it, and press **Connect iPhone** on `http://localhost:8123`.
3. If the iPhone asks, tap Trust and type its passcode. Then unplug it.

Every time: put the iPhone and the computer on the same WiFi and open Shot Lab **before** filming. Videos from before that
stay on the phone, so send those with the code on the page. Every new video is copied, not only shots, so press **Stop
copying new videos** before you film something else. It's faster with the cable plugged in.

Connecting turns on "Show this iPhone when on Wi-Fi", which you can turn off again in Apple Devices.

## Filming without touching a Samsung phone
The page can show the phone's camera and press Record for you, all over WiFi. Needs a Samsung phone with Android 11 or
newer, and Android Studio on the computer (Shot Lab uses its `adb`).

Once:
1. On the phone, turn on developer options: Settings > About phone > Software information, tap Build number 7 times.
2. In the phone's camera app pick Slow motion, 240 fps. In its settings, turn on Settings to keep > Camera mode.
3. Put the computer and the phone on the robot's WiFi. On the phone open Settings > Developer options > Wireless
   debugging, turn it on, and pick Always allow on this network.
4. Open `http://localhost:8123` on the computer, press **Connect phone**, and scan the code from the phone's Wireless
   debugging screen (Pair device with QR code).

Every time:
1. Check that Wireless debugging is still on. The phone can turn it off when it restarts or leaves the WiFi.
2. Press **Open camera**. Press Rotate view if the picture is sideways.
3. Start teleop, press **Record**, shoot 5 or more balls, press **Stop recording**.
4. Press Stop on the driver station. The video copies over by itself, and the flywheel numbers get added after that.

Keep clips short. The video goes over the same WiFi as the driver station, so don't drive while it copies.
A USB cable works too, with USB debugging turned on. It's faster. If it isn't found, update Platform-Tools in
Android Studio's SDK Manager.

## Reading it
- Each video shows the mean and **standard deviation** of the exit speed and exit angle. A lower standard deviation
  means a more consistent shooter. With fewer than 5 shots it's only a rough guess.
- Next to those are the flywheel target, hood position and kP the robot was set to. The hood position is the servo
  setting, not degrees. Older recordings don't have kP, so it's worked out from the motor power and marked that way.
  If you know what it was, add a line like `# kP=0.0062` at the top of the text in that video's `log.json`.
- Pixels are turned into inches with the ball's width. The light changes how wide it looks, so videos filmed from the
  same spot share one width. If you move the phone, its videos get their own.
- For the true speed, film something of a known size held where the balls leave the shooter. Then put that video's
  `start.jpg` in `data/scales` as `<name>.jpg`, with a `<name>.json` like `{"px_per_inch": 10.5}`, and restart. Every
  video from that spot uses it, without measuring again. Videos from an older spot without one get an asterisk.
- Shots with a different flywheel target, hood position or kP are never averaged together.
- **All videos together** has buttons to show only some flywheel targets, hood positions or kPs, for the table and the
  plots. **Compare any two things** plots one dot per shot, with what you pick on each axis.
- **Plots** shows every shot in order (to see if later shots drift), a bell curve with the same mean and standard
  deviation, and a box plot. The numbers on the dots are shot numbers.
- With 2 or more matched videos, a card at the top puts all their shots together. Click a row to see its videos.
  Keep the phone in the same place.
- Under the main numbers there's a button for every shot. Click a false one to stop counting it, and click it again to
  count it. The numbers and plots update by themselves.
- **Don't count this video** keeps a whole video out of **All videos together**, for example when the phone was tilted.
  A red line there names videos where the balls fell at the wrong speed, because their speeds are probably off.
- Every run is copied off the robot while Shot Lab is open, so you can do several runs before measuring.
- Each video says which robot log it goes with. If **Robot logs** (`tools/robotlogs`) copied that log, it's marked with
  the video's name in the log list on GitHub too. Only the name is uploaded, never the video.
- Videos stay on the page after a restart, each with the robot log it was matched to. **Measure again** redoes one.
- A side view can't see left/right misses.
- **Details** says how fast the balls fell in the video. It should be near 425 in/s² (386 plus air drag). If it's far
  off, check the ball size and that the phone was level.

Set the exact ball diameters under Settings. A wrong size shifts every speed by the same percent.

## Shots that go in the hive
**Show hive** on a video draws the raised cell from the side, and says which shots go in from the distance you pick.
Distances are from the **center of the robot to the front edge** of the raised cell's opening (its bottom edge), like in
the robot code. The ball leaves about 0.85 in in front of the robot's center, up to 1.5 in more or less depending on
which way the robot faces.

Under **All videos together** there's the same for every setting, with the best distance. The hive's size is from the
game manual (section 9, version TU06). It can't see misses to the left or right, and doesn't count bounces.
**Fully filmed** says how many shots stayed in the picture down to the opening. The rest are worked out from there.

Type in how high the ball is when it leaves the shooter. It starts at 14.3 in, the height of the Limelight's lens.

## Move to another computer
Open **Move to another computer** on the page, press **Save everything**, and copy the file over, for example on a USB
drive. On the other computer, set Shot Lab up as above and press **Load a saved file** in the same place. The phone has to
be connected again there. Don't put the file on GitHub, because the videos are in it.

## Problems
- **Page won't open on the phone:** both need the robot's WiFi. Turn off mobile data if the phone keeps leaving it.
- **Robot not found:** `python shotlab.py --robot <address>`, or open `http://192.168.43.1:8080/shotlog` in a browser,
  save it, and use "Use a log file".
- **Watch the video** on the results card: step through frames, change the speed, jump to a shot, or press
  **Show path** to draw the balls' paths over it, and pick which ones. Hiding a path doesn't change the numbers. If
  your browser can't play the phone's video, Shot Lab makes a copy it can play.
- **Bounces** off the floor aren't counted as shots. Neither is anything less than half as fast as the fastest shot,
  which is usually a ball carried by hand.
- **Videos** are kept in `data/`. Press **Delete** on a video to remove it from the computer. The phone keeps its copy.

Tests: `python -m unittest`
