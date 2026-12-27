###gmapping with abot###
gnome-terminal --window -e 'bash -c "source ~/abot_ws/devel/setup.bash;roslaunch abot_bringup agv_base.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; source ~/abot_ws/devel/setup.bash; roslaunch abot_bringup uav_location.launch; exec bash"' \
--tab -e 'bash -c "sleep 10; source ~/abot_ws/devel/setup.bash; roslaunch navigation car_navigation.launch; exec bash"' \
--tab -e 'bash -c "sleep 10; source ~/abot_ws/devel/setup.bash; roslaunch uav_mission uav_mission.launch; exec bash"' \
