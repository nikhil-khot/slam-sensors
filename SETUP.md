# Setup — start here

One-time setup for EECE 5550 "Sensors in SLAM". About 45 minutes, mostly waiting for installs.
Stuck? Full details and troubleshooting: [`Code/setup/README.md`](Code/setup/README.md).

## 1. Get Ubuntu 22.04

**Windows:** open **PowerShell as Administrator** and run

```powershell
wsl --install -d Ubuntu-22.04
```

Restart if asked, open **Ubuntu 22.04** from the Start menu, and pick a Linux username + password.
It must be **22.04** — a plain `wsl --install` gives 24.04, which won't work.

**Mac:** install Ubuntu 22.04 in a virtual machine — [UTM](https://mac.getutm.app) (free) or Parallels.
Apple M1–M4 chips need the **ARM64** image. Give the VM at least 8 GB RAM, 4 CPU cores and a 60 GB disk.
Do every step below in the VM's terminal.

## 2. Accept the invite and log in to GitHub (inside Ubuntu)

The repo is private. Accept mic0430's invitation (email, or https://github.com/notifications), then:

```bash
sudo apt update && sudo apt install -y git
git config --global user.name "<github-username>"
git config --global user.email "<your-github-noreply-email>"     # GitHub → Settings → Emails
```

Then the line for your computer:

- **Windows** (needs [Git for Windows](https://git-scm.com/download/win)) — the first clone opens a browser sign-in:
  ```bash
  git config --global credential.helper "/mnt/c/Program\ Files/Git/mingw64/bin/git-credential-manager.exe"
  ```
- **Mac VM** — GitHub → Settings → Developer settings → Personal access tokens → **Tokens (classic)** →
  Generate, tick **repo**, copy it. The first clone asks for a password: paste the token.
  ```bash
  git config --global credential.helper store
  ```

## 3. Clone and install

```bash
mkdir -p ~/eece5550_ws/src
git clone https://github.com/mic0430/EECE5550_Proj.git ~/eece5550_ws/src/EECE5550
cd ~/eece5550_ws/src/EECE5550/Code/setup
bash setup_ros2_humble_wsl.sh            # asks for your password once, then ~15-30 min
source ~/.bashrc
```

## 4. Check it works (both must pass)

```bash
bash setup_ros2_humble_wsl.sh --check    # every line "ok"
bash smoke_test.sh                       # opens Gazebo + RViz2 for ~1 min, must end in PASSED
```

## 5. Send your versions to the team (your first branch)

```bash
bash setup_ros2_humble_wsl.sh --manifest
cd ~/eece5550_ws/src/EECE5550
git checkout -b setup/<your-name>
cp ~/eece5550_env_*.txt Code/setup/manifests/
git add Code/setup/manifests && git commit -m "Manifest for <your-name>'s machine"
git push -u origin setup/<your-name>
```

Then on GitHub click **Compare & pull request**. That's Stage 0.2 done.

## 6. Try the simulation

```bash
ros2 launch tb3_slam_sim sim.launch.py          # Gazebo + robot + RViz2 (~30-60 s to open)
```

Drive from a second terminal (click into it first) with either tool — **`teleop_twist_keyboard` is more responsive**:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # i forward, , back, j/l turn, u/o forward + turn, k STOP; z = slower
ros2 run turtlebot3_teleop teleop_keyboard             # w/x speed up/down (0.01 m/s per press), a/d turn, s STOP
```

Both keep the robot moving until you press their stop key. Close everything with Ctrl+C. If Gazebo asks to save, choose **Discard**.

**From now on:** one branch per task and a pull request — mic0430 reviews and merges it. Never commit to `main`
directly. Don't edit `Project Log/` (mic0430 keeps it up to date — just say what to log). Your tasks:
[`README.md`](README.md) → *Who does what*. Something failed? Tell mic0430 what and where.
