Host checks for antisway.c (not part of the firmware build).
  gcc -O2 -I.. test_antisway.c ../antisway.c -lm -o t && ./t          # shaper vs pendulum table, SWAY maths
  gcc -O2 -shared -fPIC -I.. ../antisway.c -lm -o libas.so && python3 sim_auto_fw.py   # Auto travel loop
