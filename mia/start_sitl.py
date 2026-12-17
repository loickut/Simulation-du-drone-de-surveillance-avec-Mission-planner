import dronekit_sitl

print("================================")
print("   DEMARRAGE ARDUCOPTER SITL")
print("================================")

# Lancement du simulateur
sitl = dronekit_sitl.start_default()

print("\n[SUCCESS] Simulateur démarré !")
print("Adresse :", sitl.connection_string())

input("\nAppuie sur ENTREE pour arrêter le simulateur...")

# Arrêt propre
sitl.stop()

print("Simulateur arrêté.")