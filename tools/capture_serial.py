"""Capture des mesures de IMU_noise.ino (partie 4.1) dans data.csv.

Usage (fermer d'abord le moniteur serie de VS Code, sinon le port est occupe) :
    pip install pyserial
    python tools/capture_serial.py COM5
    python tools/capture_serial.py COM5 --out data.csv --baud 115200

Le script ouvre le port (ce qui redemarre la carte), envoie 's' pour lancer
l'acquisition, garde uniquement les lignes "psi_acc psi_gyro" et s'arrete a la
ligne "# FIN" (ou Ctrl+C : ce qui a ete recu est conserve).
Format ecrit : une ligne "psi_acc psi_gyro" par echantillon, separateur espace
(lu par kalman_analyse.m).
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial manquant : pip install pyserial")


def main():
    ap = argparse.ArgumentParser(description="Capture serie -> data.csv")
    ap.add_argument("port", help="port serie, ex. COM5 ou /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="data.csv")
    ap.add_argument("--max", type=int, default=0, help="arret apres N points (0 = jusqu'a '# FIN')")
    args = ap.parse_args()

    with serial.Serial(args.port, args.baud, timeout=2) as ser, open(args.out, "w") as f:
        # la Mega redemarre a l'ouverture du port : on attend qu'elle demande le depart
        # (envoyer 's' pendant le bootloader risquerait d'etre perdu)
        t_lim = time.time() + 15
        while time.time() < t_lim:
            ligne = ser.readline().decode("ascii", errors="ignore").strip()
            if ligne:
                print(ligne)
            if "Envoie" in ligne:
                break
        else:
            print("Pas de message de la carte : envoi de 's' quand meme")
        ser.write(b"s")
        n = 0
        t0 = time.time()
        try:
            while True:
                ligne = ser.readline().decode("ascii", errors="ignore").strip()
                if not ligne:
                    continue
                if ligne.startswith("#"):
                    print(ligne)
                    if ligne.startswith("# FIN"):
                        break
                    continue
                champs = ligne.split()
                if len(champs) != 2:
                    continue
                try:
                    a, g = float(champs[0]), float(champs[1])
                except ValueError:
                    continue                # ligne coupee au demarrage
                f.write(f"{a} {g}\n")
                n += 1
                if n % 1000 == 0:
                    print(f"{n} points ({time.time() - t0:.0f} s)")
                if args.max and n >= args.max:
                    break
        except KeyboardInterrupt:
            print("Arret manuel")
    print(f"{n} points enregistres dans {args.out}")


if __name__ == "__main__":
    main()
