import numpy as np 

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

#Abstand zwischen den Achsen in cm 
l_1 = 21.3  #Schulter bis Unterarm 
l_2 = 16.3  #Unterarm bis Handgelenk 

#Andere Parameter 
kmax = 100      #Anzahl der Iterationsschritte
error = 1e-3    #Toleranz für den Fehler (0.001)

#Startwinkel (in Bogenmaß)
x = np.array([np.radians(90),np.radians(90)])   #np.radians wandelt Grad in Bogenmaß um 

#Formel:    x = x -inv(J) * F      // sprich (x_neu = x_alt - f/f´)
#Fehlervektor 
def F(x):       
    phi1 = x[0]
    phi2 = x[1]
    return np.array([       #aktuelle Position - Ziel   
        l_1*np.cos(phi1) + l_2*np.cos(phi1 + phi2) - x_Ziel,
        l_1*np.sin(phi1) + l_2*np.sin(phi1 + phi2) - y_Ziel
    ])
#Jacobi-Matrix
def J(x):
    phi1 = x[0]
    phi2 = x[1]
    return np.array([
        [-l_1*np.sin(phi1) - l_2*np.sin(phi1 + phi2), -l_2*np.sin(phi1 + phi2)],
        [ l_1*np.cos(phi1) + l_2*np.cos(phi1 + phi2),  l_2*np.cos(phi1 + phi2)]
    ])

#Newtonverfahren 
k = 0
while np.linalg.norm(F(x)) > error and k < kmax:    #np.linalg.norm Betrag des Vekors zwischen Ist- und Sollwert 
    delta = np.linalg.solve(J(x), F(x))     #löst J * delta = F
    x = x - delta
    k += 1 
    print(f"Iteration {k}: Fehler = {np.linalg.norm(F(x)):.2e}")

# ---------- Ergebnis ----------
if np.linalg.norm(F(x)) <= error:
    print(f"Konvergiert nach {k} Iterationen")
    print(f"phi1 = {np.degrees(x[0]):.2f} Grad")
    print(f"phi2 = {np.degrees(x[1]):.2f} Grad")
else:
    print("Keine Konvergenz (Ziel evtl. unerreichbar oder Startwert ungünstig)")