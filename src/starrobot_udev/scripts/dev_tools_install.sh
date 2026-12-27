#!/bin/bash
#sudo apt-get update
#sudo apt-get install python-gudev
#sudo apt-get install -y avahi-daemon
#sudo apt-get install -y openssh-server
#sudo apt-get install -y arduino-core
#sudo easy_install pip
#sudo pip install -U platformio
#sudo rm -rf ~/.platformio/
sudo cp ~/cwkj_ws/src/starrobot_project/starrobot_udev/dev_rules/58-starrobot.rules /etc/udev/rules.d/
echo "Installation Done"

