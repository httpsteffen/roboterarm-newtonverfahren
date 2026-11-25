import numpy as np 
import time
import board 
from adafruit_motor import servo 
from adafruit_pca9685 import PCA9685

# Eingabe der Zielkoordinaten
x_eingabe = input("Bitte gebe die gewünschte X-Koordinate ein: ")
y_eingabe = input("Bitte gebe die gewünschte Y-Koordinate ein: ")
phi_eingabe = input("Bitte gebe die gewünschte Position des Greifers ein: ")    #in Grad eingeben von 0 bis ca 150°
#Fehlerbehandlungsblock:
try:
    x_Ziel = float(x_eingabe) #Umwandlung von str in float
    y_Ziel = float(y_eingabe)
    phi_Ziel = np.radians(float(phi_eingabe))      #Text zu Zahl => in Bogenmaß 
    print(f"Zielkoordinaten: ({x_Ziel}, {y_Ziel},{phi_Ziel})")   #f-String (formatted string literal)
except ValueError:
    print("Ungültige Eingabe – bitte gib gültige Zahlen ein (z. B. 50 oder 50.5).") 

#Abstand zwischen den Achsen in cm 
l_1 = 21.3  #Schulter bis Unterarm 
l_2 = 16.3  #Unterarm bis Handgelenk 
l_3 = 8.5   #Handgelenk bis Mitte Greifer 

#Andere Parameter 
kmax = 100      #Anzahl der Iterationsschritte
error = 1e-3    #Toleranz für den Fehler (0.001)

#Startwerte (in Bogenmaß), werden nacheinander ausprobiert
startwerte = [
    np.radians([30, 30, 30]),    #np.radians wandelt Grad in Bogenmaß um 
    np.radians([60, 60, 30]),
    np.radians([90, 60, 0]),
    np.radians([45, 100, 45]),
    np.radians([120, 30, 60]),
]  

#Formel:    x = x -inv(J) * F      // sprich (x_neu = x_alt - f/f´)
#Fehlervektor 
def F(x):       
    phi1 = x[0]
    phi2 = x[1]
    phi3 = x[2]
    return np.array([       #aktuelle Position - Ziel   
        l_1*np.cos(phi1) + l_2*np.cos(phi1 + phi2) + l_3*np.cos(phi1 + phi2 + phi3) - x_Ziel,
        l_1*np.sin(phi1) + l_2*np.sin(phi1 + phi2) + l_3*np.sin(phi1 + phi2 + phi3) - y_Ziel,
        phi1 + phi2 + phi3 - phi_Ziel,
    ])
#Jacobi-Matrix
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
                                                       l_3*np.cos(phi1 + phi2 + phi3)],
        [1, 1, 1]
    ])

#Newtonverfahren 
def newton(x_start):
    x = x_start.copy()
    k = 0
    while np.linalg.norm(F(x)) > error and k < kmax:    #np.linalg.norm Betrag des Vekors zwischen Ist- und Sollwert 
        delta = np.linalg.solve(J(x), F(x))     #löst J * delta = F
        x = x - delta
        k += 1 
    konvergiert = np.linalg.norm(F(x)) <= error    #np... macht eine Zahl aus F(x) vergleicht mit error und gibt eine True oder False aus
    return x, konvergiert

#Prüffunktion für die Servogrenzen
def im_bereich(x):
    grad = np.degrees(x)
    return np.all(grad >= 0) and np.all(grad <= 150)

loesung = None
for start in startwerte:
    x, ok = newton(start)
    if ok and im_bereich(x):
        loesung = np.arctan2(np.sin(x), np.cos(x))   # auf -180° bis 180° normieren
        break                                        # erste brauchbare Lösung genügt

# ---------- Ergebnis ----------
if loesung is not None:
    print("Lösung gefunden:")
    print(f"phi1 = {np.degrees(loesung[0]):.2f} Grad")
    print(f"phi2 = {np.degrees(loesung[1]):.2f} Grad")
    print(f"phi3 = {np.degrees(loesung[2]):.2f} Grad")
else:
    print("Keine Lösung innerhalb der Servogrenzen gefunden.")

#Hardware-Setup 

i2c = board.I2C()    # uses board.SCL and board.SDA  (muss nur die richtigen GPIOs verwenden, nicht noch im Code angeben)

pca = PCA9685(i2c)

pca.frequency = 50 

servo_shoulder = servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)    #channels gibt den Steckplatz auf dem pca an , pulse wurde auf den Servo angepasst (siehe Aufdruck)
servo_elbow = servo.Servo(pca.channels[1], min_pulse=500, max_pulse=2500)
servo_wrist = servo.Servo(pca.channels[2], min_pulse=500, max_pulse=2500)


servo_shoulder.angle = np.degrees(loesung[0])
servo_elbow.angle = np.degrees(loesung[1])
servo_wrist.angle = np.degrees(loesung[2])