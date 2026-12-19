"""Test du gain de la boucle externe vitesse (Kv, commande 'w') de robot.ino.

Usage : py tools/test_w.py COM6
Robot couche et immobile au lancement ; le redresser, le LACHER, le rattraper/redresser a chaque chute.
Pour chaque Kv : jusqu'a 10 s robot lache -> temps tenu, deplacement x, vitesse moyenne, decalage de consigne.
Resultats aussi dans test_w_resultats.txt.
"""
import serial, time, re, sys, statistics as st

PORT = sys.argv[1] if len(sys.argv) > 1 else 'COM6'
DUREE = 10.0
KV = [0, 1, -1, 2, -2]
rx = re.compile(r"psi:(-?[\d.]+),u:(-?[\d.]+),cons:(-?[\d.]+),x:(-?[\d.]+),v:(-?[\d.]+)")
log = open('test_w_resultats.txt', 'w', encoding='utf-8')

def out(msg):
    print(msg, flush=True); log.write(msg + '\n'); log.flush()

s = serial.Serial(PORT, 115200, timeout=0.1)

def lire(duree, stop_chute=False):
    t = time.time(); txt = ''
    while time.time() - t < duree:
        txt += s.read(2000).decode(errors='ignore')
        if stop_chute and 'Chute' in txt:
            break
    return txt, time.time() - t

def envoyer(cmd):
    s.write((cmd + '\n').encode()); time.sleep(0.15)

def arme():
    s.read(5000); s.write(b'?'); time.sleep(0.3)
    return 'MOTEURS ON' in s.read(3000).decode(errors='ignore')

def attendre_armement(tmax=60):
    t = time.time()
    while time.time() - t < tmax:
        if arme():
            return True
    return False

out('Boot... ne bouge pas le robot')
lire(5)
s.write(b'l'); time.sleep(0.3)        # affichage 20 Hz
out('Redresse le robot (LED clignote puis fixe), puis LACHE-le')

res = []
for kv in KV:
    envoyer(f'w{kv}')                 # remet aussi x a 0 et la consigne a consigneRef
    if not arme():
        out(f'  Kv={kv} : attente armement (redresse le robot)...')
        if not attendre_armement():
            out('  pas arme en 60 s : essai saute'); continue
    time.sleep(1.5)                   # le temps de le lacher
    envoyer(f'w{kv}')                 # nouvelle origine de x une fois lache
    s.read(5000)
    txt, duree = lire(DUREE, stop_chute=True)
    chute = 'Chute' in txt
    if chute:
        txt = txt.split('Chute')[0]
    lignes = [tuple(map(float, m.groups())) for m in rx.finditer(txt)]
    if len(lignes) < 5:
        out(f'Kv={kv:3} : trop peu de donnees (chute immediate ?)'); res.append((kv, 0, True, 0, 0, 0)); continue
    psi, u, cons, x, v = zip(*lignes)
    tenue = len(lignes) / 20.0
    xfin = x[-1]; vabs = st.mean(map(abs, v)); dcons = max(cons) - min(cons)
    out(f"Kv={kv:3} : tenu {tenue:4.1f} s  chute={'OUI' if chute else 'non'}  x final={xfin:6.2f} tr  "
        f"|v| moy={vabs:.2f} tr/s  v max={max(map(abs, v)):.2f}  consigne {min(cons):.2f}..{max(cons):.2f}")
    res.append((kv, tenue, chute, abs(xfin), vabs, dcons))

# meilleur : tient le plus longtemps, puis se deplace le moins
best = max(res, key=lambda r: (r[1], -r[3]))
out(f'MEILLEUR : w{best[0]}  (tenu {best[1]:.1f} s, |x final| = {best[3]:.2f} tr)')
envoyer(f'w{best[0]}')
if arme():
    s.write(b'g'); time.sleep(0.3)
out('Fin (moteurs coupes).')
