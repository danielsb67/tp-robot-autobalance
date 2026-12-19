"""Reglage automatique par essais du PID d'angle (robot.ino).

Usage : py tools/autotune.py COM6
Robot couche et immobile au lancement (reset = mesure du biais gyro).
Le redresser quand la LED s'eteint ; le rattraper / redresser a chaque chute.
Pour chaque jeu de gains : 5 s de mesure -> ecart-type de (psi - consigne), commande moyenne, chute.
Resultats aussi ecrits dans autotune_resultats.txt.
"""
import serial, time, re, sys, statistics as st

PORT = sys.argv[1] if len(sys.argv) > 1 else 'COM6'
DUREE = 5.0
KP = [12, 15, 18, 21, 24]
KD = [0.3, 0.5, 0.8, 1.0]
KI = [0.6, 2, 5, 10]
KI_DEPART = 0.6
rx = re.compile(r"psi:(-?[\d.]+),u:(-?[\d.]+),cons:(-?[\d.]+),x:(-?[\d.]+),v:(-?[\d.]+)")
log = open('autotune_resultats.txt', 'w', encoding='utf-8')

def out(msg):
    print(msg, flush=True); log.write(msg + '\n'); log.flush()

s = serial.Serial(PORT, 115200, timeout=0.1)
buf = ''

def lire(duree):
    t = time.time(); txt = ''
    while time.time() - t < duree:
        txt += s.read(2000).decode(errors='ignore')
    return txt

def envoyer(cmd):
    s.write((cmd + '\n').encode()); time.sleep(0.15)

def attendre_armement(tmax=60):
    t = time.time(); txt = ''
    while time.time() - t < tmax:
        txt += s.read(2000).decode(errors='ignore')
        if 'MOTEURS ON' in txt:
            return True
        # 'MOTEURS ON' n'apparait qu'avec '?' : on interroge l'etat regulierement
        if int(time.time() - t) % 1 == 0:
            s.write(b'?'); time.sleep(0.3)
    return False

out('Boot... ne bouge pas le robot')
txt = lire(4)
if 'Filtre =' not in txt:
    txt += lire(3)
envoyer('m0'); envoyer('w0'); envoyer('z0')   # autocorrection et cascade coupees pendant le reglage
s.write(b'l'); time.sleep(0.3)                  # affichage 20 Hz
out('Redresse le robot maintenant (LED clignote puis fixe)')

def essai(kp, ki, kd):
    envoyer(f'p{kp}'); envoyer(f'i{ki}'); envoyer(f'd{kd}')
    s.write(b'?'); time.sleep(0.2)
    if 'MOTEURS ON' not in s.read(3000).decode(errors='ignore'):
        out('  attente armement (redresse le robot)...')
        if not attendre_armement():
            out('  pas arme en 60 s : essai saute'); return None
        time.sleep(1.0); s.read(5000)
    t0 = time.time()
    txt = lire(DUREE)
    chute = 'Chute' in txt
    if chute:
        txt = txt.split('Chute')[0]
    e = []; u = []; v = []
    for m in rx.finditer(txt):
        psi, uu, cons, x, vv = map(float, m.groups())
        e.append(psi - cons); u.append(uu * 10); v.append(vv)
    if len(e) < 5:
        return dict(kp=kp, ki=ki, kd=kd, chute=True, n=len(e), sd=99, umoy=0, uabs=0, vabs=0)
    tenue = len(e) / 20.0
    r = dict(kp=kp, ki=ki, kd=kd, chute=chute, n=len(e), tenue=tenue,
             sd=st.pstdev(e), umoy=st.mean(u), uabs=st.mean(map(abs, u)), vabs=st.mean(map(abs, v)))
    out(f"kp={kp:5} ki={ki:5} kd={kd:4}  tenue={tenue:4.1f}s chute={'OUI' if chute else 'non'}  "
        f"sd(psi-c)={r['sd']:.2f} deg  u moy={r['umoy']:6.1f}  |u| moy={r['uabs']:6.1f}  |v| moy={r['vabs']:.2f} tr/s")
    return r

def score(r):
    if r is None: return 1e9
    return (100 if r['chute'] else 0) + r['sd'] + 0.005 * r['uabs'] + 0.5 * r['vabs'] - 0.1 * r.get('tenue', 0)

res = []
out('=== Phase 1 : kp x kd (ki = %s) ===' % KI_DEPART)
for kp in KP:
    for kd in KD:
        r = essai(kp, KI_DEPART, kd)
        if r: res.append(r)
best = min(res, key=score)
out(f"Meilleur kp/kd : kp={best['kp']} kd={best['kd']}")

out('=== Phase 2 : ki ===')
res2 = []
for ki in KI:
    r = essai(best['kp'], ki, best['kd'])
    if r: res2.append(r)
best2 = min(res2, key=score) if res2 else best
out(f"RESULTAT : kp={best2['kp']} ki={best2['ki']} kd={best2['kd']}")
envoyer(f"p{best2['kp']}"); envoyer(f"i{best2['ki']}"); envoyer(f"d{best2['kd']}")
s.read(5000); s.write(b'?'); time.sleep(0.3)
if 'MOTEURS ON' in s.read(3000).decode(errors='ignore'):   # 'g' bascule : seulement si en marche
    s.write(b'g'); time.sleep(0.3)
out('Moteurs coupes (ou robot tombe). Fin. Gains gagnants actifs jusqu au prochain reset.')
