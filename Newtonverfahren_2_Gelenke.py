import numpy as np 
import time
import board 
from adafruit_motor import servo 
from adafruit_pca9685 import PCA9685
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

#Startwert
startwert = np.radians([60, -40, -40])     #np.radians wandelt Grad in Bogenmaß um 
start_grad = np.degrees(startwert)

#Eingabe Auswahlmenü 
print('==================================================================')
print('                          Auswahlmenü')
print('==================================================================')
print('(1)  Pick')
print('(2)  Pick and Place \n' )

auswahl_eingabe = input("Bitte gebe die gewünschte Funktionsweise ein: ")

if auswahl_eingabe in ("1","2"):
    print("Deine Auswahl (" ,auswahl_eingabe, ") wird ausgeführt")
else:
    raise SystemExit("Ungültige Eingabe")
    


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

#Grenzen
grenze_min = np.radians([0, -95, -100])
grenze_max = np.radians([150, 50, 47])   # Schulter, Ellbogen, Handgelenk

def newton(x):
    k = 0
    while np.linalg.norm(F(x)) > error and k < kmax:    #np.linalg.norm Betrag des Vekors zwischen Ist- und Sollwert 
        delta = np.linalg.lstsq(J(x), F(x), rcond=None)[0]     #löst J * delta = F
        x = x - delta       #x ist der Vektor aus den 3 Werten für die Winkel
        x = np.clip(x, grenze_min, grenze_max)   # jedes Gelenk mit eigener Grenze
        k += 1 
    konvergiert = np.linalg.norm(F(x)) <= error    #np... macht eine Zahl aus F(x) vergleicht mit error und gibt eine True oder False aus
    return x, konvergiert

#Auswahl berechnung 

if auswahl_eingabe == ("1"):
    # NEU: direkter Aufruf, keine Schleife und keine im_bereich-Funktion mehr
    ergebnis, ok = newton(startwert)

    if not ok:
        print("Ziel nicht erreichbar (mit den Servogrenzen 0°–150°).")
        raise SystemExit

    winkel = np.degrees(ergebnis)             # ab hier alles in Grad
    winkel_2 = (0, 0, 0)                      # nur damit im Offset kein Fehler erscheint 
    print(f"Schulter: {winkel[0]:.1f}°, Ellbogen: {winkel[1]:.1f}°, Handgelenk: {winkel[2]:.1f}°")      #.f rundet auf eine Nachkommastelle

if auswahl_eingabe ==("2"):
    ergebnis, ok = newton(startwert)
    
    if not ok:
        print("Ziel nicht erreichbar (mit den Servogrenzen 0°–150°).")
        raise SystemExit
    
    winkel = np.degrees(ergebnis)             # ab hier alles in Grad
    print(f"Schulter: {winkel[0]:.1f}°, Ellbogen: {winkel[1]:.1f}°, Handgelenk: {winkel[2]:.1f}°")
    ausgangswerte = (ergebnis)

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

    ergebnis, ok = newton(ausgangswerte)
        
    if not ok:
        print("Ziel nicht erreichbar (mit den Servogrenzen 0°–150°).")
        raise SystemExit
        
    winkel_2 = np.degrees(ergebnis)             # ab hier alles in Grad
    print(f"Schulter: {winkel_2[0]:.1f}°, Ellbogen: {winkel_2[1]:.1f}°, Handgelenk: {winkel_2[2]:.1f}°")

"""===================================================
#Hardware-Setup 
==================================================="""

i2c = board.I2C()    # uses board.SCL and board.SDA  (muss nur die richtigen GPIOs verwenden, nicht noch im Code angeben)

pca = PCA9685(i2c)

pca.frequency = 50 

#Offset-Funktion
#Funktion für servo_shoulder
offset_shoulder = 2/15 * winkel[0] +10  # Steigung m =(y2-y1) / 90  // y2 ist Winkel Abweichung bei 90° und y1 bei 0 // +10 Winkel von y1
#Funktion für servo_elbow
offset_elbow = 17/90 * (winkel[1] + 90) + 13
#Funktion für servo_wrist
offset_wrist = 1/6 * (winkel[2] +90) + 20

#Offset-Funktion für die Berechnung von Position 1 nach Position 2 
#Funktion für servo_shoulder
offset_shoulder = 2/15 * winkel_2[0] +10  
#Funktion für servo_elbow
offset_elbow = 17/90 * (winkel_2[1] + 90) + 13
#Funktion für servo_wrist
offset_wrist = 1/6 * (winkel_2[2] +90) + 20

#Offset-Funktion für Startwert 
offset_shoulder_startwert = 2/15 * start_grad[0] +10  
#Funktion für servo_elbow
offset_elbow_startwert = 17/90 * (start_grad[1] + 90) + 13
#Funktion für servo_wrist
offset_wrist_startwert = 1/6 * (start_grad[2] + 90) + 20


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
servo_elbow.angle    = float(offset_elbow_startwert + start_grad[1] + 90)
servo_wrist.angle    = float(offset_wrist_startwert + start_grad[2] + 90)
time.sleep(5)

if auswahl_eingabe == ("1"):
    servo_shoulder.angle = float(offset_shoulder + winkel[0])    
    servo_elbow.angle    = float(offset_elbow + winkel[1] + 90)
    servo_wrist.angle    = float(offset_wrist + winkel[2] + 90)
    time.sleep(5)

if auswahl_eingabe == ("2"):
    servo_shoulder.angle = float(offset_shoulder + winkel[0])    
    servo_elbow.angle    = float(offset_elbow + winkel[1] + 90)
    servo_wrist.angle    = float(offset_wrist + winkel[2] + 90)
    time.sleep(5)

    servo_shoulder.angle = float(offset_shoulder + winkel_2[0])    
    servo_elbow.angle    = float(offset_elbow + winkel_2[1] + 90)
    servo_wrist.angle    = float(offset_wrist + winkel_2[2] + 90)
    time.sleep(5)





# Gelenkpositionen aus den Winkeln berechnen (Vorwärtskinematik)
def gelenke(phi):
    winkel_summe = np.cumsum(phi)                   # phi1, phi1+phi2, phi1+phi2+phi3
    laengen = np.array([l_1, l_2, l_3])
    x_achse = np.concatenate(([0], np.cumsum(laengen * np.cos(winkel_summe))))
    y_achse = np.concatenate(([0], np.cumsum(laengen * np.sin(winkel_summe))))
    return x_achse, y_achse

if auswahl_eingabe == "1":
    positionen = [ergebnis]
else:
    positionen = [ausgangswerte, ergebnis]          # Position 1 und Position 2

fig, achsen = plt.subplots(1, len(positionen), figsize=(6 * len(positionen), 5), squeeze=False)

for nummer, (ax, phi) in enumerate(zip(achsen[0], positionen), start=1):
    x_achse, y_achse = gelenke(phi)
    ax.plot(x_achse, y_achse, "o-", linewidth=3, label="Arm")
    # Greiferspitze = Ziel (auf 0,001 cm genau)
    ax.plot(x_achse[-1], y_achse[-1], "rx", markersize=12, markeredgewidth=3, label="Ziel")
    ax.set_title(f"Position {nummer}: ({x_achse[-1]:.1f}, {y_achse[-1]:.1f})")
    ax.axis("equal")        # gleiche Skalierung, sonst ist der Arm verzerrt
    ax.grid(True)
    ax.set_xlabel("x in cm")
    ax.set_ylabel("y in cm")
    ax.legend()

fig.tight_layout()
fig.savefig("arm.png", dpi=150)