# drone-autopilot-test-task

1. Встановити Mission Planner (Win or Ubuntu)
https://ardupilot.org/planner/ 

2. Запустити SITL симулятор

    Встановити вітер параметрами SIM_WIND_SPD = 4, SIM_WIND_DIR = 30 SIM_WIND_TURB = 2, SIM_WIND_TURB_FREQ= 0.2

3. Встановити dronekit
https://dronekit.io/ 
pip install dronekit

ЗАДАЧА:

Створити скрипт, який виконує зліт і направляє коптер з точки А в точку Б у режимі Stabilize, утримуючи висоту. Та після прибуття сідає ідеально в точку Б. Використовуйте   RC Override та утримуйте одне значення Yaw весь політ! (Чим ближче, тим вищий бал за це завдання.) 

Точка А = Точка Старту : [ 50.450739, 30.461242 ]
Точка Б = [ 50.443326, 30.448078 ] Висота : 200 м



Запуск скрипта:
cd /c/LIUBOMYR/MissionPlanner/py_scripts/
py -3.11 script_001.py

Запуск SITL
py -3.11 -m dronekit_sitl copter --home=50.450739,30.461242,0,0
