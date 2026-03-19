import tkinter as tk
import math
import random

# --- CONSTANTES ---
L = 30.0
C = 1.0
PAS_TEMPS_MS = 10
TAILLE_PAS = 5
GAIN_ROTATION = 0.1
simulation_active = False
BRUIT_GLISSEMENT = 0.05
BRUIT_ASYMETRIE = 0.1


# --- CLASSE VOITURE ---
class Voiture:
    def __init__(self, canvas, x_centre, y_centre, largeur=60, hauteur=30, longueur_roue=20, largeur_roue=5):
        self.canvas = canvas
        self.x_centre = x_centre
        self.y_centre = y_centre

        self.largeur = largeur
        self.hauteur = hauteur
        self.longueur_roue = longueur_roue
        self.largeur_roue = largeur_roue
        self.angle_voiture_rad = 0.0
        self.L = L
        self.c = C
        self.x_cible = x_centre
        self.y_cible = y_centre
        self.trajectoire_active = False

        # Dessin du robot
        self.corps = self.canvas.create_polygon(0, 0, 0, 0, 0, 0, 0, 0, fill="blue")
        self.roues = [self.canvas.create_polygon(0, 0, 0, 0, 0, 0, 0, 0, fill="black") for _ in range(2)]
        self.points_roues_arrière = [self.canvas.create_oval(0, 0, 0, 0, fill="red") for _ in range(2)]
        self.bille_avant = self.canvas.create_oval(0, 0, 0, 0, fill="green")

        self.mettre_a_jour_position()

    def mettre_a_jour_position(self):
        rad_V = self.angle_voiture_rad
        cos_V = math.cos(rad_V)
        sin_V = math.sin(rad_V)
        xc, yc = self.x_centre, self.y_centre
        demi_L = self.largeur / 2
        demi_H = self.hauteur / 2

        xb = xc + demi_L * cos_V
        yb = yc + demi_L * sin_V
        coins = [(xb - demi_L * cos_V + demi_H * sin_V, yb - demi_L * sin_V - demi_H * cos_V),
                 (xb + demi_L * cos_V + demi_H * sin_V, yb + demi_L * sin_V - demi_H * cos_V),
                 (xb + demi_L * cos_V - demi_H * sin_V, yb + demi_L * sin_V + demi_H * cos_V),
                 (xb - demi_L * cos_V - demi_H * sin_V, yb - demi_L * sin_V + demi_H * cos_V)]
        pos_corps = []
        for c in coins: pos_corps.extend(c)
        self.canvas.coords(self.corps, *pos_corps)

        for i in range(2):
            px, py = (0, -demi_H) if i == 0 else (0, demi_H)
            cx = xc + (px * cos_V - py * sin_V)
            cy = yc + (px * sin_V + py * cos_V)
            r_l, r_h = self.longueur_roue / 2, self.largeur_roue / 2
            coords_r = [cx - r_l * cos_V + r_h * sin_V, cy - r_l * sin_V - r_h * cos_V,
                        cx + r_l * cos_V + r_h * sin_V, cy + r_l * sin_V - r_h * cos_V,
                        cx + r_l * cos_V - r_h * sin_V, cy + r_l * sin_V + r_h * cos_V,
                        cx - r_l * cos_V - r_h * sin_V, cy - r_l * sin_V + r_h * cos_V]
            self.canvas.coords(self.roues[i], *coords_r)
            self.canvas.coords(self.points_roues_arrière[i], cx - 3, cy - 3, cx + 3, cy + 3)

        nx, ny = xc + self.largeur * cos_V, yc + self.largeur * sin_V
        self.canvas.coords(self.bille_avant, nx - 4, ny - 4, nx + 4, ny + 4)

    def avancer_cible(self, x_cible, y_cible):
        self.x_cible = x_cible
        self.y_cible = y_cible
        self.trajectoire_active = True

        print("\n--- NOUVELLE CIBLE ---")
        print(f"DEPART : ({self.x_centre:.2f}, {self.y_centre:.2f})")
        print(f"CIBLE  : ({x_cible:.2f}, {y_cible:.2f})")
        print("----------------------")

        self.canvas.create_oval(x_cible - 5, y_cible - 5, x_cible + 5, y_cible + 5, outline="red", width=2)

    def avancer_un_pas(self):
        if not self.trajectoire_active:
            return

        dx = self.x_cible - self.x_centre
        dy = self.y_cible - self.y_centre
        dist_restante = math.sqrt(dx ** 2 + dy ** 2)

        if dist_restante < TAILLE_PAS:
            self.trajectoire_active = False
            print(f"\n[SUCCÈS] Cible atteinte à une distance de {dist_restante:.2f}")
            return

        # Le robot ralentit s'il est à moins de 50 pixels
        vitesse_adaptee = TAILLE_PAS
        if dist_restante < 50:
            vitesse_adaptee = max(1.5, TAILLE_PAS * (dist_restante / 50))

        dist_mouvement = min(vitesse_adaptee, dist_restante)

        # Calcul impulsions
        impulsions = self._calculer_impulsions_simple(
            [self.x_centre, self.y_centre],
            [self.x_centre + dx * (dist_mouvement / dist_restante),
             self.y_centre + dy * (dist_mouvement / dist_restante)],
            self.L, self.c, math.degrees(self.angle_voiture_rad)
        )

        # Bruit
        f_g = random.uniform(1.0 - BRUIT_GLISSEMENT, 1.0 + BRUIT_GLISSEMENT)
        f_d = random.uniform(1.0 - BRUIT_GLISSEMENT, 1.0 + BRUIT_GLISSEMENT)
        S1, S2 = (self.c * impulsions[0]) * f_g, (self.c * impulsions[1]) * f_d

        # Physique
        old_x, old_y = self.x_centre, self.y_centre
        delta_x_loc = (S1 + S2) / 2
        delta_theta = (S1 - S2) / self.L
        theta_moyen = self.angle_voiture_rad + (delta_theta / 2.0)

        self.x_centre += delta_x_loc * math.cos(theta_moyen)
        self.y_centre += delta_x_loc * math.sin(theta_moyen)
        self.angle_voiture_rad += delta_theta

        self.canvas.create_line(old_x, old_y, self.x_centre, self.y_centre, fill="gray", dash=(2, 2))
        self.mettre_a_jour_position()

        # TÉLÉMÉTRIE CONSOLE
        angle_deg = (math.degrees(self.angle_voiture_rad) + 180) % 360 - 180
        print(
            f"POS: ({self.x_centre:6.1f}, {self.y_centre:6.1f}) | ANG: {angle_deg:6.1f}° | DIST_CIBLE: {dist_restante:6.2f}")

    def _calculer_impulsions_simple(self, start_pos, end_pos, L, c, theta_initial_deg):
        dx_g = end_pos[0] - start_pos[0]
        dy_g = end_pos[1] - start_pos[1]
        if dx_g == 0 and dy_g == 0: return [0.0, 0.0]

        D_corde = math.sqrt(dx_g ** 2 + dy_g ** 2)
        theta_corde = math.atan2(dy_g, dx_g)
        erreur_cap = (theta_corde - math.radians(theta_initial_deg) + math.pi) % (2 * math.pi) - math.pi

        gain_actuel = GAIN_ROTATION
        if D_corde < 20: gain_actuel *= 0.5

        delta_theta = erreur_cap * gain_actuel
        somme = (2 * D_corde) / c
        diff = (L * delta_theta) / c
        return [(somme + diff) / 2, (somme - diff) / 2]


# --- FONCTIONS ---
def boucle_avancer():
    if simulation_active:
        voiture.avancer_un_pas()
        fenetre.after(PAS_TEMPS_MS, boucle_avancer)


def lancer_simulation():
    global simulation_active
    simulation_active = True
    voiture.avancer_cible(400, 100)
    bouton.destroy()
    boucle_avancer()


# --- INTERFACE ---
fenetre = tk.Tk()
fenetre.title("Simulation Robotique (Télémétrie en Console)")
canvas = tk.Canvas(fenetre, width=1100, height=700, bg="#F0F0F0")
canvas.pack(fill="both", expand=True)

voiture = Voiture(canvas, x_centre=100, y_centre=350)

bouton = tk.Button(fenetre, text="Lancer la simulation", command=lancer_simulation, bg="blue", fg="white",
                   font=("Arial", 12, "bold"))
bouton.place(x=20, y=20)

print("Système prêt. Cliquez sur 'Lancer' dans la fenêtre pour démarrer le flux de données.")
fenetre.mainloop()