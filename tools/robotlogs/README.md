# Robot logs

Copies every log off the robot, keeps it on this computer, and uploads it to the team's log repository on GitHub as
soon as there's internet.

**Start:** open **Robot logs** on your desktop. **Stop:** close its window. Nothing runs when it's closed.

## Set up once per computer
You need Python 3.9 or newer, [Git](https://git-scm.com) (comes with Git LFS on Windows) and Android Studio.

1. In this folder: `python robotlogs.py setup <address of the log repository>`. Sign in to GitHub if it asks.
2. Deploy the robot code, so new logs have the alliance, match number and code version in them.

Run the same command again after changing `robotlogs.py`. It runs from its own copy, so switching branches is safe.

## While the window is open
- **Connected to the robot** (WiFi or USB): new logs are copied to `RobotLogs/logs` in your user folder. It waits until
  no opmode is running, so it never slows the robot down.
- **Connected to the internet**: they're uploaded. It doesn't have to be at the same time as the robot.

The robot itself only keeps its newest 100 logs, or about 2 GB, and deletes the oldest even if they were never copied. So
connect to it after every practice.

## Finding a log
- The log repository's front page lists every log by day, with opmode, alliance, match, how long it ran, battery and
  the code it was running.
- The window shows the newest 20. Type a number and a note, like `1 new turret P`, and the note is
  added to that list.

- **Shot Lab video** has the name of the video that was filmed during that run, if there is one. Shot Lab
  (`tools/shotlab`) fills it in. The video itself stays on the computer.

`lt a1b2c3d +edits` under Code means commit `a1b2c3d` on branch `lt`, plus changes that weren't committed yet.

## Opening several at once
In AdvantageScope: **File > Open Log(s)...**, go to `RobotLogs/logs`, Ctrl+click the ones you want and open them
together. They show up as `Log0`, `Log1` and so on, lined up using when the robot was enabled. In older versions the
menu item is **Open Multiple...** and takes up to 10.

## Problems
- **What is it doing?** The window says when it copies or uploads something, and shows any errors.
- **One log won't copy or upload?** The others still go through, and it keeps trying that one.
- **Closed it too early?** Nothing is lost. It picks up where it stopped the next time you open it.
- **Deleting a log** from `RobotLogs/logs` also takes it off the list on GitHub. This computer won't copy it
  from the robot again, but another one that never had it still can.
- **GitHub storage**: free accounts and organizations get 10 GiB. If it fills up, uploads stop with an error and logs
  stay safe on this computer. Every new computer downloads all the logs once, and GitHub allows 10 GiB of that a month.

Tests: `python -m unittest`
