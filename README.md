# PK_Disparity_Extender
Implementacija Disparity Extender algoritma.

Algoritam pronalazi kutove na kojima dolazi do velike promjene u udaljenosti izmjerene lidarom te se pretpostavlja da ta promjena označava rub prepreke.
Smjer vozila je određen kao smjer najveće udaljenosti do prepreke nakon proširivanja prepreka za širinu vozila.

Dodatno brzina vozila je proporcionalna udaljenosti od prepreke u novom smjeru kretanja.


# Pokretanje
Pokretanje simulatora:
ros2 launch f1tenth_gym_ros gym_bridge_launch.py config:=/sim_ws/config/sim_config.yaml

Pokretanje Disparity Extender algoritma
ros2 launch pk_disparity_extended launch_disparity_extended.py
