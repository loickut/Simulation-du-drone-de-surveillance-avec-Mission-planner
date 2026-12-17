#!/usr/bin/env python
# -- coding: utf-8 --

# ==========================================
# PROJET DRONE - DOMAINE MIA (ULC-Icam)
# Connexion automatique à Mission Planner
# Le programme lance le simulateur ArduCopter (SITL), ouvre Mission Planner,
# attend qu'il se connecte tout seul au drone (rien à cliquer), puis connecte DroneKit.
# ==========================================

from __future__ import print_function

# Importation des bibliothèques
import time
import sys
import os
import socket       # relais des messages du simulateur
import subprocess   # lancement de Mission Planner
import threading    # le relais tourne en même temps que le programme
import collections
import collections.abc
import math

try:
    from geopy.exc import GeocoderServiceError
    from geopy.geocoders import Nominatim
except ImportError as exc:
    raise SystemExit("Dépendance manquante : installez geopy avec 'pip install geopy'.") from exc

# DroneKit utilise collections.MutableMapping, qui n'existe plus depuis Python 3.10
collections.MutableMapping = collections.abc.MutableMapping

try:
    from dronekit import connect, LocationGlobalRelative, Command # connexion au drone et gestion de la mission
    from pymavlink import mavutil   # messages MAVLink
    import dronekit_sitl            # simulateur ArduCopter
except ImportError:
    # Les bibliothèques sont installées seulement dans Python 3.10 :
    # si VS Code a lancé un autre Python, on relance le programme avec Python 3.10
    if "Python310" in sys.executable:
        raise
    print("Bibliothèques introuvables : relance du programme avec Python 3.10...")
    programme = subprocess.Popen([r"C:\Program Files\Python310\python.exe"] + sys.argv)
    while programme.poll() is None:
        try:
            time.sleep(1)
        except KeyboardInterrupt:
            pass 
    sys.exit()

# ==========================================
# ESPACE DE CONFIGURATION GLOBALE
# ==========================================

DEFAULT_START = (-4.455756, 15.288177)   # base du drone (ULC-Icam)
MISSION_PLANNER = r"C:\Program Files (x86)\Mission Planner\MissionPlanner.exe"
DISTANCE_MAX = 15000
RAYON_MIN = 5
RAYON_MAX = 100
mp_connected = False      # devient True quand Mission Planner répond
os.system("")             # active les couleurs dans la console Windows

#APPARENCE DU TERMINAL
class TerminalStyle:
    """Gestion des retours visuels pour l'opérateur au sol."""
    CYAN = '\033[96m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    RED = '\033[91m'
    BOLD = '\033[1m'
    RESET = '\033[0m'

def demander_nombre(message, conversion, minimum, maximum=None):
    while True:
        try:
            valeur = conversion(input(message))
            if valeur >= minimum and (maximum is None or valeur <= maximum):
                return valeur
        except ValueError:
            pass
        print(f"Valeur invalide (minimum {minimum}"
              f"{', maximum ' + str(maximum) if maximum is not None else ''}).")

def demander_mission():
    print("\nMissions disponibles (simulation SITL uniquement) :")
    print("1. Stationnaire au lieu choisi")
    print("2. ORBITE : le drone se déplace en cercle autour du lieu")
    print("3. LACET SUR PLACE : le drone ne se déplace pas, il change seulement de cap")
    choix = demander_nombre("Choix (1-3) : ", int, 1, 3)
    type_mission = ("stationnaire", "cercle", "lacet")[choix - 1]
    lieu = input("Nom du lieu à simuler : ").strip()
    if not lieu:
        raise ValueError("Le nom du lieu ne peut pas être vide.")
    try:
        resultat = Nominatim(user_agent="mia_sitl_mission", timeout=10).geocode(lieu)
    except GeocoderServiceError as exc:
        raise RuntimeError(f"Échec du géocodage de « {lieu} » : {exc}") from exc
    if resultat is None:
        raise ValueError(f"Aucun lieu trouvé pour « {lieu} ».")

    duree_min, duree_max = (12, 360) if type_mission == "lacet" else (1, 600)
    duree = demander_nombre(f"Durée en secondes ({duree_min}-{duree_max}) : ",
                            int, duree_min, duree_max)
    rayon = (demander_nombre(f"Rayon du cercle en mètres ({RAYON_MIN}-{RAYON_MAX}) : ",
                             float, RAYON_MIN, RAYON_MAX)
             if type_mission == "cercle" else None)
    altitude = demander_nombre("Altitude en mètres (10-30) : ", int, 10, 30)
    vitesse = demander_nombre("Vitesse simulée (1-10 m/s) : ", float, 1, 10)
    batterie = demander_nombre("Capacité de batterie (minimum 2000 mAh) : ", int, 2000)
    print(f"Lieu : {resultat.address}")
    if rayon is not None:
        print(f"Trajectoire : orbite de {rayon:g} m autour du lieu.")
    print(f"Mission : {type_mission}, {duree} s, altitude {altitude} m, "
          f"vitesse {vitesse:g} m/s, batterie {batterie} mAh")
    if type_mission == "lacet":
        print("Lacet sur place : le drone pivote sans se déplacer.")
    return {"latitude": resultat.latitude, "longitude": resultat.longitude,
            "altitude": altitude, "vitesse": vitesse, "batterie": batterie,
            "type": type_mission, "duree": duree, "rayon": rayon}

# ==========================================
# LANCEMENT AUTOMATIQUE (SIMULATEUR + MISSION PLANNER)
# ==========================================

def start_simulator(start):
    """Lance le simulateur ArduCopter 3.3 avec le drone posé sur la base."""
    print(f"\n{TerminalStyle.CYAN} > Démarrage du simulateur ArduCopter...{TerminalStyle.RESET}")
    os.system("taskkill /f /im apm.exe >nul 2>&1")  # ferme un ancien simulateur resté ouvert
    simulator = dronekit_sitl.SITL()
    simulator.download("copter", "3.3")  # téléchargé seulement la première fois
    simulator.launch(["--model", "quad", f"--home={start[0]},{start[1]},300,0"], await_ready=True, restart=True)
    return simulator

def mavlink_relay():
    """
    Le simulateur n'accepte qu'une seule connexion (TCP 5760) : ce relais envoie ses messages
    à Mission Planner (UDP 14550, il s'y connecte tout seul) ET à DroneKit (UDP 14560),
    et renvoie leurs réponses au simulateur.
    """
    global mp_connected
    simulator = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
    to_mp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    to_mp.bind(("127.0.0.1", 14555))
    to_dronekit = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    to_mp.setblocking(False)
    to_dronekit.setblocking(False)
    while True:
        try:
            message = simulator.recv_match(blocking=True, timeout=0.01)
        except Exception:
            return  # simulateur arrêté : fin du relais
        for sock, port in [(to_mp, 14550), (to_dronekit, 14560)]:
            try:
                if message and message.get_type() != "BAD_DATA":
                    sock.sendto(message.get_msgbuf(), ("127.0.0.1", port))  # drone -> station sol
                response = sock.recv(65536)
                simulator.write(response)  # station sol -> drone
                if port == 14550 and response:
                    mp_connected = True
            except OSError:
                pass  # rien reçu, ou personne n'écoute encore

def open_mission_planner(restart=False):
    """
    Ouvre Mission Planner : au démarrage, il trouve tout seul le drone (UDP 14550).
    restart=True : on le ferme d'abord, pour qu'il refasse cette recherche automatique.
    """
    if not os.path.exists(MISSION_PLANNER):
        print(f"{TerminalStyle.RED} [!] Mission Planner introuvable : {MISSION_PLANNER}{TerminalStyle.RESET}")
        return
    already_open = os.system("tasklist | findstr MissionPlanner.exe >nul") == 0
    if already_open:
        if not restart:
            return  # déjà ouvert : il a peut-être déjà trouvé le drone
        print(f"{TerminalStyle.YELLOW} > Mission Planner ne se connecte pas : redémarrage...{TerminalStyle.RESET}")
        os.system("taskkill /im MissionPlanner.exe >nul 2>&1")     # fermeture normale
        time.sleep(5)
        os.system("taskkill /f /im MissionPlanner.exe >nul 2>&1")  # forcée s'il est encore ouvert
    print(f"{TerminalStyle.CYAN} > Ouverture de Mission Planner...{TerminalStyle.RESET}")
    subprocess.Popen([MISSION_PLANNER], cwd=os.path.dirname(MISSION_PLANNER),
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)  # pas ses messages dans le terminal

def wait_for_mission_planner():
    """Attend que Mission Planner soit connecté au drone simulé ; sans connexion après 60 s, on le relance."""
    print(" Attente de la connexion automatique de Mission Planner...")
    waited = 0
    while not mp_connected:
        print(f" ... {waited} s", end='\r')
        time.sleep(1)
        waited += 1
        if waited % 60 == 0:
            print()
            open_mission_planner(restart=True)
    print(f"\n {TerminalStyle.GREEN}Mission Planner connecté.{TerminalStyle.RESET}")

def preparer_mission(drone, mission, distance_max):
    latitude, longitude = mission["latitude"], mission["longitude"]
    altitude, vitesse = mission["altitude"], mission["vitesse"]
    depart = drone.location.global_frame

    lat1, lon1 = math.radians(depart.lat), math.radians(depart.lon)
    lat2, lon2 = math.radians(latitude), math.radians(longitude)
    dlat, dlon = lat2 - lat1, lon2 - lon1

    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    distance_calculee = 6371000 * 2 * math.asin(math.sqrt(a))

    distance_totale_estimee = distance_calculee * 2
    tours = None
    if mission["type"] == "cercle":
        circonference = 2 * math.pi * mission["rayon"]
        tours = max(1, int(round(vitesse * mission["duree"] / circonference)))
        distance_totale_estimee += tours * circonference
    print(f"Distance aller simple : {distance_calculee:.2f} m")
    print(f"Distance totale estimée aller-retour : {distance_totale_estimee:.2f} m")
    if tours is not None:
        duree_estimee = tours * circonference / vitesse
        print(f"Orbites planifiées : {tours} à {mission['rayon']:g} m de rayon "
              f"(durée estimée : {duree_estimee:.0f} s).")
    if distance_totale_estimee > distance_max:
        print("Destination refusée : elle dépasse la distance maximale.")
        return False

    commandes = drone.commands
    commandes.download()
    commandes.wait_ready()
    commandes.clear()

    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
    commandes.add(Command(
        0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 1, 0, 0, 0, 0, depart.lat, depart.lon, altitude
    ))
    commandes.add(Command(
        0, 0, 0, frame, mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
        0, 1, 1, vitesse, -1, 0, 0, 0, 0
    ))
    if mission["type"] == "stationnaire":
        commandes.add(Command(
            0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 1, mission["duree"], 0, 0, 0, latitude, longitude, altitude
        ))
    elif mission["type"] == "cercle":
        commandes.add(Command(
            0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
            0, 1, tours, 0, mission["rayon"], 0,
            latitude, longitude, altitude
        ))
    else:
        commandes.add(Command(
            0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 1, 0, 0, 0, 0, latitude, longitude, altitude
        ))
        for _ in range(4):
            commandes.add(Command(
                0, 0, 0, frame, mavutil.mavlink.MAV_CMD_CONDITION_YAW,
                0, 1, 90, 360.0 / mission["duree"], 1, 1, 0, 0, 0
            ))
        commandes.add(Command(
            0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 1, mission["duree"], 0, 0, 0, latitude, longitude, altitude
        ))
    commandes.add(Command(
        0, 0, 0, frame, mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
        0, 1, 0, 0, 0, 0, 0, 0, 0
    ))
    commandes.upload()
    commandes.next = 0
    print("Mission envoyée au simulateur.")

    delai = time.time() + 30
    while not drone.is_armable and time.time() < delai:
        time.sleep(1)
    if not drone.is_armable:
        print("Le drone simulé n'est pas prêt à être armé.")
        return False

    mode_mapping = drone._master.mode_mapping()
    auto_mode = mode_mapping.get("AUTO") if mode_mapping else None
    if auto_mode is None:
        print("Le mode AUTO n'est pas disponible pour ce simulateur.")
        return False

    drone.armed = True
    delai = time.time() + 30
    while not drone.armed and time.time() < delai:
        time.sleep(1)
    if not drone.armed:
        print(f"Impossible d'armer le drone simulé (mode actuel : {drone.mode.name}).")
        return False

    commandes.next = 0
    # ArduCopter 3.3 ignore la commande DO_SET_MODE utilisée par le setter DroneKit.
    drone._master.mav.set_mode_send(
        drone._master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        auto_mode
    )
    delai = time.time() + 10
    while drone.mode.name != "AUTO" and time.time() < delai:
        time.sleep(0.5)
    if drone.mode.name != "AUTO":
        print(f"Mission non démarrée : le mode AUTO n'a pas été accepté "
              f"(mode actuel : {drone.mode.name}).")
        return False

    drone._master.mav.command_long_send(
        drone._master.target_system,
        drone._master.target_component,
        mavutil.mavlink.MAV_CMD_MISSION_START,
        0, 0, 0, 0, 0, 0, 0, 0
    )
    altitude_depart = drone.location.global_relative_frame.alt
    delai = time.time() + 30
    while (drone.location.global_relative_frame.alt < altitude_depart + 2
           and drone.armed and time.time() < delai):
        time.sleep(1)
    if drone.location.global_relative_frame.alt < altitude_depart + 2:
        print("La mission est en AUTO, mais le drone simulé n'a pas décollé.")
        return False

    print(f"Mission simulée démarrée en mode AUTO à {vitesse} m/s.")
    return True

# ==========================================
# POINT D'ENTRÉE DU PROGRAMME
# ==========================================

def main():
    try:
        mission = demander_mission()
    except (ValueError, RuntimeError) as exc:
        print(f"{TerminalStyle.RED}{exc}{TerminalStyle.RESET}")
        return

    print(f"{TerminalStyle.BOLD}{TerminalStyle.CYAN}")
    print("=====================================================")
    print("      CONNEXION AUTOMATIQUE À MISSION PLANNER       ")
    print(f"====================================================={TerminalStyle.RESET}")

    # 1. Lancement du simulateur, le drone est posé sur la base
    simulator = start_simulator(DEFAULT_START)

    # 2. Relais des messages : simulateur -> Mission Planner + DroneKit
    threading.Thread(target=mavlink_relay, daemon=True).start()

    # 3. Ouverture de Mission Planner APRÈS le simulateur : le drone existe déjà, il s'y connecte tout seul
    open_mission_planner()
    wait_for_mission_planner()

    # 4. Connexion de DroneKit au drone
    link = "udpin:127.0.0.1:14560"
    print(f"\nÉtablissement du lien de données sur {link}...")
    try:
        drone = connect(link, wait_ready=True, timeout=60)
    except Exception as e:
        print(f"{TerminalStyle.RED} Connexion impossible : {e}{TerminalStyle.RESET}")
        simulator.stop()
        return

    # 5. Vérification du signal GPS et état du drone
    while drone.gps_0.fix_type < 3:
        print(" Recherche d'un signal GPS valide...")
        time.sleep(1)
    home = drone.location.global_frame
    print(f" Position de la base : Latitude = {home.lat}, Longitude = {home.lon}")
    print(f" Mode : {drone.mode.name} | Drone armé : {drone.armed} | Batterie : {drone.battery.level} %")
    print(f"\n{TerminalStyle.BOLD}{TerminalStyle.GREEN}Tout est connecté : le drone est visible "
          f"dans Mission Planner.{TerminalStyle.RESET}")


    # 6. Préparation de la mission
    if not preparer_mission(drone, mission, DISTANCE_MAX):
        print(f"{TerminalStyle.RED} Mission non préparée : fermeture du simulateur.{TerminalStyle.RESET}")
        drone.close()
        simulator.stop()
        return

    # 7. Fermeture
    input("\nAppuyez sur Entrée pour fermer le simulateur (Mission Planner reste ouvert)...")
    drone.close()
    simulator.stop()

if __name__ == "__main__":
    main()