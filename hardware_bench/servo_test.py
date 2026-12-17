#!/usr/bin/env python3
"""
Test du servo de largage avec le support imprimé, depuis le Raspberry Pi 4.

Mêmes impulsions que dans ArduPilot : 1 500 µs = goupille en place (GRIP_GRAB),
1 100 µs = goupille tirée (GRIP_RELEASE).

Câblage : fil marron (masse) -> broche 6 ; fil rouge (+5 V) -> broche 2 ; fil orange (signal) -> broche 12 (GPIO 18).
Si le Pi redémarre quand le servo bouge, alimenter le servo par une alimentation 5 V séparée
(en gardant la masse commune avec le Pi).

Exemple : python3 servo_test.py
"""
import time
from gpiozero import Servo

GRAB_US, RELEASE_US = 1500, 1100
# Servo de gpiozero : valeur -1 -> 1,0 ms ; 0 -> 1,5 ms ; +1 -> 2,0 ms
servo = Servo(18, min_pulse_width=1.0e-3, max_pulse_width=2.0e-3)
to_val = lambda us: (us - 1500) / 500

servo.value = to_val(GRAB_US)
input("Goupille en place (1 500 µs). Accrocher la boucle du kit, puis appuyer sur Entrée pour larguer...")
t0 = time.perf_counter()
servo.value = to_val(RELEASE_US)
print("Commande de largage envoyée (1 100 µs). Filmer au ralenti avec le téléphone pour mesurer le temps.")
time.sleep(2)
servo.value = to_val(GRAB_US)
time.sleep(1)
servo.detach()
print("Retour en position 1 500 µs. Test terminé.")
