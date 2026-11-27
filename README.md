# PK_Disparity_Extender

Implementacija **Disparity Extender** algoritma za autonomnu vožnju i izbjegavanje prepreka.

## Pregled algoritma

Algoritam pronalazi kutove pri kojima dolazi do velike promjene u udaljenosti izmjerenoj LiDAR-om te se pretpostavlja da ta promjena označava rub prepreke. Smjer kretanja vozila određuje se kao smjer najveće udaljenosti do prepreke nakon proširivanja prepreka za širinu vozila.

Dodatno, brzina vozila proporcionalna je udaljenosti do prepreke u odabranom smjeru kretanja.

## Pokretanje

### 1. Pokretanje simulatora

```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py config:=/sim_ws/config/sim_config.yaml
```

### 2. Pokretanje Disparity Extender algoritma

```bash
ros2 launch pk_disparity_extended launch_disparity_extended.py
```
