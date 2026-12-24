#!/bin/bash


#NOTE CHANGE PASSWORD STUFF TO BE AN ENV VARIABLE
#
## over ssh: take picture
#sshpass -p '__' ssh pi@10.243.92.36 "rpicam-still -e png -o capture.png"
#
## use scp to grab picture
#sshpass -p '__' scp pi@10.243.92.36:/home/pi/ME74/capture.png .

# over ssh: run scanning script
sshpass -e ssh ssh pi@10.243.92.36 "cd ~; source env/bin/activate; cd ~/ME74/; python3 -u RunGantryScanner.py"

# use scp to grab output csv file
sshpass -e ssh scp pi@10.243.92.36:/home/pi/ME74/snake_hgc1200_log.csv .

# run pythonScript outputs csv
"C:/Users/lawer/PyCharmMiscProject/.venv/Scripts/python.exe" -u "C:/Users/lawer/PyCharmMiscProject/scanPlaceCompare.py"

"C:/Users/lawer/PyCharmMiscProject/.venv/Scripts/python.exe" -u "C:/Users/lawer/PyCharmMiscProject/partIdentification.py"

"C:/Users/lawer/PyCharmMiscProject/.venv/Scripts/python.exe" -u "C:/Users/lawer/PyCharmMiscProject/graphing.py"
