import numpy as np 
import time
import board 
from adafruit_motor import servo 
from adafruit_pca9685 import PCA9685
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

#Startwert
startwert = np.radians([70, 10, 10])     #np.radians wandelt Grad in Bogenmaß um 
start_grad = np.degrees(startwert)

# Eingabe der Zielkoordinaten
x_eingabe = input("Bitte gebe die gewünschte X-Koordinate ein: ")
y_eingabe = input("Bitte gebe die gewünschte Y-Koordinate ein: ")

#Fehlerbehandlungsblock:
try:
    x_Ziel = float(x_eingabe) #Umwandlung von str in float
    y_Ziel = float(y_eingabe)
    print(f"Zielkoordinaten: ({x_Ziel}, {y_Ziel})")   #f-String (formatted string literal)
except ValueError:
    print("Ungültige Eingabe – bitte gib gültige Zahlen ein (z. B. 50 oder 50.5).")
    raise SystemExit

#Abstand zwischen den Achsen in cm 
l_1 = 16.5  #Schulter bis Unterarm 
l_2 = 16.5  #Unterarm bis Handgelenk 
l_3 = 8.5   #Handgelenk bis Mitte Greifer 

#Andere Parameter 
kmax = 100      #Anzahl der Iterationsschritte
error = 1e-3    #Toleranz für den Fehler (0.001)

#Formel:    x = x -inv(J) * F      // sprich (x_neu = x_alt - f/f´)
#Fehlervektor       2x3 Matrix
def F(x):       
    phi1 = x[0]
    phi2 = x[1]
    phi3 = x[2]
    return np.array([       #aktuelle Position - Ziel   
        l_1*np.cos(phi1) + l_2*np.cos(phi1 + phi2) + l_3*np.cos(phi1 + phi2 + phi3) - x_Ziel,
        l_1*np.sin(phi1) + l_2*np.sin(phi1 + phi2) + l_3*np.sin(phi1 + phi2 + phi3) - y_Ziel
    ])

#Jacobi-Matrix  2x3
def J(x):
    phi1 = x[0]
    phi2 = x[1]
    phi3 = x[2]
    return np.array([
        [-l_1*np.sin(phi1) - l_2*np.sin(phi1 + phi2) - l_3*np.sin(phi1 + phi2 + phi3),
                           - l_2*np.sin(phi1 + phi2) - l_3*np.sin(phi1 + phi2 + phi3),
                                                     - l_3*np.sin(phi1 + phi2 + phi3)],
        [ l_1*np.cos(phi1) + l_2*np.cos(phi1 + phi2) + l_3*np.cos(phi1 + phi2 + phi3),
                             l_2*np.cos(phi1 + phi2) + l_3*np.cos(phi1 + phi2 + phi3),
                                                       l_3*np.cos(phi1 + phi2 + phi3)]
    ])

def newton(x):
    k = 0
    while np.linalg.norm(F(x)) > error and k < kmax:    #np.linalg.norm Betrag des Vekors zwischen Ist- und Sollwert 
        delta = np.linalg.lstsq(J(x), F(x), rcond=None)[0]     #löst J * delta = F
        x = x - delta       #x ist der Vektor aus den 3 Werten für die Winkel
        x = np.clip(x, 0, np.radians(150))  #begrenzt die Werte auf den Bereich 0 bis 150 => Wenn größer oder kleiner, dann wird der Wert auf 0 oder 150 gesetzt 
        k += 1 
    konvergiert = np.linalg.norm(F(x)) <= error    #np... macht eine Zahl aus F(x) vergleicht mit error und gibt eine True oder False aus
    return x, konvergiert

# NEU: direkter Aufruf, keine Schleife und keine im_bereich-Funktion mehr
ergebnis, ok = newton(startwert)

if not ok:
    print("Ziel nicht erreichbar (mit den Servogrenzen 0°–150°).")
    raise SystemExit

winkel = np.degrees(ergebnis)             # ab hier alles in Grad
print(f"Schulter: {winkel[0]:.1f}°, Ellbogen: {winkel[1]:.1f}°, Handgelenk: {winkel[2]:.1f}°")

#Hardware-Setup 

i2c = board.I2C()    # uses board.SCL and board.SDA  (muss nur die richtigen GPIOs verwenden, nicht noch im Code angeben)

pca = PCA9685(i2c)

pca.frequency = 50 

#Offset-Funktion
#Funktion für servo_shoulder
offset_shoulder = 2/15 * winkel[0] +10  # Steigung m =(y2-y1) / 90  // y2 ist Winkel Abweichung bei 90° und y1 bei 0 // +10 Winkel von y1
#Funktion für servo_elbow
offset_elbow = 17/90 * winkel[1] + 13
#Funktion für servo_wrist
offset_wrist = 1/6 * winkel[2] + 20

#Offset-Funktion für Startwert 
offset_shoulder_startwert = 2/15 * start_grad[0] +10  
#Funktion für servo_elbow
offset_elbow_startwert = 17/90 * start_grad[1] + 13
#Funktion für servo_wrist
offset_wrist_startwert = 1/6 * start_grad[2] + 20


servo_shoulder = servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)
servo_elbow    = servo.Servo(pca.channels[1], min_pulse=500, max_pulse=2500)
servo_wrist    = servo.Servo(pca.channels[2], min_pulse=500, max_pulse=2500)

"""
#Kalibrierung 
senkrecht = [90,0,0]

#Offset-Funktion
#Funktion für servo_shoulder
offset_shoulder = 1/6 * senkrecht[0] +15 
#Funktion für servo_elbow
offset_elbow = 4/15 * senkrecht[1] + 48
#Funktion für servo_wrist
offset_wrist = 23/90 * senkrecht[2] + 15

servo_shoulder.angle = float(offset_shoulder + senkrecht[0])
servo_elbow.angle    = float(offset_elbow + senkrecht[1])
servo_wrist.angle    = float(offset_wrist + senkrecht[2])
print(servo_wrist.angle)
"""

#Auf Ausgangsposition bringen
servo_shoulder.angle = float(offset_shoulder_startwert + start_grad[0])
servo_elbow.angle    = float(offset_elbow_startwert + start_grad[1])
servo_wrist.angle    = float(offset_wrist_startwert + start_grad[2])

time.sleep(10)

servo_shoulder.angle = float(offset_shoulder + winkel[0])    
servo_elbow.angle    = float(offset_elbow + winkel[1])
servo_wrist.angle    = float(offset_wrist + winkel[2])
time.sleep(1)


# Gelenkpositionen aus den Winkeln berechnen (Vorwärtskinematik)
phi1, phi2, phi3 = ergebnis

x_achse = [
    0,                                                   # Schulter
    l_1*np.cos(phi1),                                    # Ellbogen
    l_1*np.cos(phi1) + l_2*np.cos(phi1 + phi2),          # Handgelenk
    l_1*np.cos(phi1) + l_2*np.cos(phi1 + phi2) + l_3*np.cos(phi1 + phi2 + phi3)   # Greifer
]
y_achse = [
    0,
    l_1*np.sin(phi1),
    l_1*np.sin(phi1) + l_2*np.sin(phi1 + phi2),
    l_1*np.sin(phi1) + l_2*np.sin(phi1 + phi2) + l_3*np.sin(phi1 + phi2 + phi3)
]

plt.plot(x_achse, y_achse, "o-", linewidth=3, label="Arm")
plt.plot(x_Ziel, y_Ziel, "rx", markersize=12, markeredgewidth=3, label="Ziel")
plt.axis("equal")        # gleiche Skalierung, sonst ist der Arm verzerrt
plt.grid(True)
plt.xlabel("x in cm")
plt.ylabel("y in cm")
plt.legend()
plt.savefig("arm.png", dpi=150)
