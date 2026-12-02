#!/bin/sh
# Start the band tracker from the Mac. Stop it with Ctrl-C.
# Keep your face out of the beam area; stay out of view until "following in 3D".

# stop a tracker that is still running (it holds the camera and the ports)
ssh -o HostName=192.168.1.88 pi4 'pkill -INT -f follow3d_crop.py; sleep 4; pkill -x aimcam_crop'

# sync pulse (needed after every reboot of the Pi 4B)
ssh -o HostName=192.168.1.88 pi4 'sudo ~/llts/tools/sync/pulse.sh'

# camera A on the Pi 3B
ssh pi3 'pkill -x aimcam_crop; sleep 1; nohup ~/llts/tools/track/aimcam3d_crop.sh 0 > /dev/null 2>&1 < /dev/null &'

# tracker on the Pi 4B (runs until Ctrl-C)
ssh -t -o HostName=192.168.1.88 pi4 'cd ~/llts && python3 tools/track/follow3d_crop.py'

# afterwards: stop camera A
ssh pi3 'pkill -x aimcam_crop'
