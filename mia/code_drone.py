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

# DroneKit utilise collections.MutableMapping, qui n'existe plus depuis Python 3.10
collections.MutableMapping = collections.abc.MutableMapping

try:
    from dronekit import connect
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
            pass  # Ctrl+C est géré par le programme relancé
    sys.exit()

# ==========================================
# ESPACE DE CONFIGURATION GLOBALE
# ==========================================

DEFAULT_START = (-4.455756, 15.288177)   # base du drone (ULC-Icam)
MISSION_PLANNER = r"C:\Program Files (x86)\Mission Planner\MissionPlanner.exe"
mp_connected = False      # devient True quand Mission Planner répond
os.system("")             # active les couleurs dans la console Windows

class TerminalStyle:
    """Gestion des retours visuels pour l'opérateur au sol."""
    CYAN = '\033[96m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    RED = '\033[91m'
    BOLD = '\033[1m'
    RESET = '\033[0m'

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
                simulator.write(sock.recv(65536))  # station sol -> drone
                if port == 14550:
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

# ==========================================
# POINT D'ENTRÉE DU PROGRAMME
# ==========================================

def main():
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

    # 6. Fermeture
    input("\nAppuyez sur Entrée pour fermer le simulateur (Mission Planner reste ouvert)...")
    drone.close()
    simulator.stop()

if __name__ == "__main__":
    main()