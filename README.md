# ME-Senior-Design


### User Guide

1. Physical Setup
Move the printhead all the way back and left to the reference corner (the corner with the names etched on the bottom). Always use this as the starting point.

Place the part to be scanned on the bed, centered as closely as possible. 
Power up in order: (1) 5V Raspberry Pi power supply, then (2) 24V power supply.

2. Running a Scan (~45 minutes)
Wait about 2 minutes after powering the Pi for it to boot.
Open a terminal and connect: ssh pi@10.243.92.36
Enter password: ME74
Before running make sure the circuitpython library is installed the virtual environment
Run: 
  source env/bin/activate (activates the virtual environment)
  cd ME74 (enters directory)
  python3 RunGantryScanner.py (runs code)
When prompted, enter how much to raise the Z bed in mm (0 to skip). This gets the assembly within the sensor’s range, which is 120 mm to 280 mm away from it.
Keep the area clear while the gantry and bed move.
Once the scan is complete, snake_hgc1200_log.csv will contain the scan output

3. Stopping Early / Shutting Down
Abort: Press Ctrl + C in the terminal.
Power down in reverse order: unplug 24V first, then unplug 5V Pi power.

4. File sending
Use scp to send the output file snake_hgc1200_log.csv to the computer running the post processing

5. Post-Processing
After the scan, the data has to be compared to the CAD model:
Make sure the file names are correct and the files are in the right directory.
scanPlaceCompare.py and the following files are in the same directory
The step file is called: stepFileForScanning.step
Additionally, make sure the following python libraries are installed into a virtual environment	
  matplotlib.pyplot
  numpy
  build123d
  pandas
Run the data processing script, scanPlaceCompare.py. This can take several hours.
Run graphing.py to make a graph to see visually which locations on the part don’t match the CAD model.
Run partIdentification.py to see the names of the parts whose placement in the assembly doesn’t match the CAD model


Note: A bash script, piCommuncation.sh, can do all of this in one command if the bed is already calibrated. sshpass needs to be installed for the bash file to run.

### Software Code Info

Main scan script: RunGantryScanner.py (prompts for Z-bed lift in mm, runs the XY snake scan, and logs distance sensor/ADS1115 data to /home/pi/ME74/snake_hgc1200_log.csv).

Main data processing script: scanPlaceCompare.py (make sure snake_hgc1200_log.csv and stepFileForScanning.step are in the same directory as this file, outputs height_comparison.csv to current directory)

Part identification script: partIdentification.py (make sure height_comparison.csv is in the same directory as this file, outputs to console)

Graphing script: graphing.py (make sure height_comparison.csv is in the same directory as this file, shows graph of height mismatches, user can rotate, and then final version of graph is outputted as height_comparison.png)

Bash script: piCommuncation.sh (make sure pi password is saved as environment variable called ssh and that sshpass is installed)
