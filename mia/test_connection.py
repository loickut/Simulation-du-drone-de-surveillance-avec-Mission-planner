import collections
import collections.abc

# Compatibilité avec DroneKit et Python 3.10
collections.MutableMapping = collections.abc.MutableMapping

from dronekit import connect

print("Connexion à ArduCopter SITL...") 

vehicle = connect(
    "tcp:127.0.0.1:5760",
    wait_ready=True,
    timeout=60
)

print("Connexion réussie !")
print("Type de véhicule :", vehicle.version)
print("Mode :", vehicle.mode.name)
print("GPS :", vehicle.gps_0)

vehicle.close()
print("Connexion fermée.")