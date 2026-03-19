// PACKAGE


#include <SoftwareSerial.h>
// Pin A0 = 14 (RX), Pin A1 = 15 (TX)
SoftwareSerial BTSerial (14, 15);
#include <Servo.h>;//ajoute librairie pour le servomoteur
Servo myservo; //définit le servomoteur
#include <math.h>;//ajoute une libraire permettant d'utiliser des fonctions mathématiques
#include <SPI.h>
#include <RF24.h>


// RADIO

#define pinCE   A7
#define pinCSN  A6
#define tunnel  "PIPE1"

RF24 radio(pinCE, pinCSN);

const byte adresses[][6] = {"1Node", "2Node"};




/*
--- coordonnées des cases dans minimax---

//    C_0 C_1 C_2

//     0   1   2     L_0

//     3   4   5     L_1

//     6   7   8     L_2

// C_case = 325 + (#case % 3) * 300
// L_case = 1550 - (#case / 3) * 300 (ATTENTION division entière)


---COMMUNICATION---

//    C_0 C_1 C_2

//     3   6   9     L_0

//     2   5   8     L_1

//     1   4   7     L_2





*/

//coordonnées en x du milieu des colonnes en mm
const double C_0 = 325; 
const double C_1 = 625;
const double C_2 = 925;

//coordonnées en y du milieu des lignes
const double L_0 = 1550;
const double L_1 = 1250;
const double L_2 = 950;




// --- CONSTANTES PHYSIQUES DU ROBOT ---
const double R = 34.0;        // Rayon de la roue en mm
const double L = 184.5;    // Distance entre les 2 roues en mm //177.5
const double N = 360.0; // Nb d'impulsions encodeur par tour de roue

// --- Distance (mm) par impulsion ---
const double C = (2.0 * PI * R) / N; // [c]

const double C_gauche = (2.0 * PI * R) / N; // [c]
const double C_droit = 1.006 * (2.0 * PI * R) / N; // [c]


// --- DÉFINITION DES PINS DU DRIVER ---
const int PWM1 = 10; //pin alimentation moteur 1(GAUCHE) 
const int PWM2 = 9;  //pin alimentation moteur 2 (DROITE)
const int DIR1 = 11; //pin direction du moteur 1 (GAUCHE)
const int DIR2 = 8;  //pin direction du moteur 2 (DROITE)


// --- PINS ENCODEURS ---
const int ENC1A = 6; // Pin A encodeur 1 (GAUCHE) 
const int ENC1B = 7; // Pin B encodeur 1 (GAUCHE)
const int ENC2A = 4; // Pin A encodeur 2 (DROITE)
const int ENC2B = 5; // Pin B encodeur 2 (DROITE)



//--- PIN SERVOMOTEUR---
const int servo = 2; //pin pour le servo moteur 


const int buttonPin = 3; //pin pour le boutton d'interuption


// --- VARIABLES GLOBALES ---

int pos_down = 45; //ATTENTION A MODIFIER SI BRAS A ÉTÉ DÉCROCHÉ (pour trouver position correspondant à baisser : faire myservo.write(valeur num) et voir où ça ramène, répété jusqu'à trouver val correspondant à baisser et vérifier en bougeant bras à cette val et voir si bouge avec commande)
int pos = pos_down; // Position du servomoteur (0 = relevé, pos_down = baissé)

// --- VARIABLES GLOBALES D'ODOMÉTRIE ---

volatile long pulse_count_1 = 0;  // Compteur d'impulsions pour moteur 1 (Gauche)
volatile long pulse_count_2 = 0;  // Compteur d'impulsions pour moteur 2 (Droite)

//Position de départ

double x_start = 625;
double y_start = 350;
double theta_start = 0;

// Variables pour stocker la position et l'orientation actuelles du robot
double robot_x = x_start;     // Position x globale en mm , INITIALEMENT CR au centre de la zone robot
double robot_y = y_start;     // Position y globale en mm
double robot_theta = theta_start; // Orientation globale en radians (0 = dos à l'axe Y), INITIALEMENT theta = pi/2

// Variables pour stocker l'état précédent (pour update_odometry)
long prev_pulse_1 = 0;
long prev_pulse_2 = 0;


// --- FONCTIONS DE LECTURE DES ENCODEURS (ISR) ---
// ISR pour l'encodeur 1 (Gauche)
void isr_enc1() {
  
  if (digitalRead(ENC1B)==LOW) { //pour déterminer le sens de rotation
    pulse_count_1++; // Avance
  } 
  else {
    pulse_count_1--; // Recule
  }
}

// ISR pour l'encodeur 2 (Droite)
void isr_enc2() {
  
  if (digitalRead(ENC2B)==HIGH) {//pour déterminer le sens de rotation
    pulse_count_2++; // Avance
  } 
  else {
    pulse_count_2--; // Recule
  }
}


// --- FONCTION D'ODOMÉTRIE ---
// Met à jour la position (x, y) et l'angle (theta) du robot
void update_odometry(String normalisation = "normalisé") {
  //Lecture des compteurs d'impulsions
  long current_pulse_1;
  long current_pulse_2;

  
  noInterrupts(); //permet que current_pulse ne change pas pendant cette phase
  current_pulse_1 = pulse_count_1;
  current_pulse_2 = pulse_count_2;
  interrupts();

  //calcule les impulsions faites depuis la dernière mise à jour
  long delta_n1 = current_pulse_1 - prev_pulse_1;
  long delta_n2 = current_pulse_2 - prev_pulse_2;

  // stocke les valeurs actuelles pour le prochain calcul
  prev_pulse_1 = current_pulse_1;
  prev_pulse_2 = current_pulse_2;

  //équations du modèle mathématique d'odométrie
  
  double delta_deplacement = (double)(C_gauche*delta_n1 + C_droit*delta_n2) / 2.0;
  

  double delta_theta = (double)(C_droit*delta_n2 - C_gauche*delta_n1) / (double)L;
  
  // mise à jour de la position du robot
  double ancien_theta = robot_theta;
  robot_theta += delta_theta;

  double theta_moyen = ancien_theta + (delta_theta / 2.0); //utiliser la moyenne de l'angle sur un déplacement est plus précis qu'utiliser la valeur finale (Runge-Kutta)
  
  robot_x += delta_deplacement * cos(theta_moyen); 
  robot_y += delta_deplacement * sin(theta_moyen);
  

  // garde theta entre -pi et pi
  if (robot_theta > PI && normalisation == "normalisé"){robot_theta -= 2.0 * PI;}
  if (robot_theta <= -PI && normalisation == "normalisé"){robot_theta += 2.0 * PI;}

  //BTSerial.println("updateodometry") (Ne pas décommenter quand bluetooth car sinon pas interuption pour encodeurs pendant envoie du message )
}


// --- FONCTIONS DE MOUVEMENT DE BASE ---

void tout_droit(double distance, int vitesse) {
  if (distance == 0) return;

  // ---  INITIALISATION ---
  double start_x = robot_x;
  double start_y = robot_y;
  double distance_parcourue = 0;
  double dist_totale = fabs(distance);

  // On mémorise l'angle qu'on veut garder
  double angle_objectif = robot_theta; 

  // --- CONFIGURATION DU SENS ---
  bool sens_avant = (distance >= 0);
  if (sens_avant) {
    digitalWrite(DIR1, LOW);  // Moteur 1 (Gauche) avant
    digitalWrite(DIR2, LOW);  // Moteur 2 (Droite) avant
  } else {
    digitalWrite(DIR1, HIGH); // Moteur 1 arrière
    digitalWrite(DIR2, HIGH); // Moteur 2 arrière
  }

  // --- PARAMÈTRES DU PID ET FREINAGE ---
  float Kp = 350.0;         // PUISSANCE DE LA CORRECTION
  double dist_freinage = 150.0; // Distance de freinage (mm)
  int vitesse_min = 20;     // Vitesse minimale pour ne pas caler

  // --- BOUCLE DE CONTRÔLE  ---
  while (distance_parcourue < dist_totale) {
    
    update_odometry(); // Met à jour la position et l'angle

    // --- GESTION VITESSE (Freinage progressif) ---
    double dist_restante = dist_totale - distance_parcourue;
    int vitesse_actuelle = vitesse;

    if (dist_restante < dist_freinage) {
      vitesse_actuelle = (dist_restante / dist_freinage) * vitesse; // plus on est près, moins on va vite
      if (vitesse_actuelle < vitesse_min) vitesse_actuelle = vitesse_min;
    }

    // --- CALCUL DE L'ERREUR (PID) ---
    double erreur = angle_objectif - robot_theta;

    // Correction trigonométrique (pour rester entre -PI et PI)
    while (erreur > PI) erreur -= 2.0 * PI;
    while (erreur <= -PI) erreur += 2.0 * PI;

    // Si on recule, l'erreur doit être inversée pour corriger dans le bon sens
    if (!sens_avant) erreur = -erreur;

    // Calcul de la correction
    int correction = round(Kp * erreur);

    // --- APPLICATION AUX MOTEURS ---
    // Si le robot part à gauche (erreur positive), on accélère le moteur gauche et ralentit le droit
    int vitesse_G = vitesse_actuelle - correction;
    int vitesse_D = vitesse_actuelle + correction;

    // On s'assure de rester entre 0 et 255
    vitesse_G = constrain(vitesse_G, 0, 255);
    vitesse_D = constrain(vitesse_D, 0, 255);

    analogWrite(PWM1, vitesse_G);
    analogWrite(PWM2, vitesse_D);

    // --- MISE A JOUR DISTANCE ---
    distance_parcourue = sqrt(pow(robot_x - start_x, 2) + pow(robot_y - start_y, 2));
    yield(); // Laisse le temps au processeur

    /*
    BTSerial.print("angle : ");
    BTSerial.print(robot_theta);
    BTSerial.print("  x : ");          (Ne pas décommenter quand bluetooth car sinon pas interuption pour encodeurs pendant envoie du message )
    BTSerial.print(robot_x);
    BTSerial.print("  y : ");
    BTSerial.println(robot_y); // Le println uniquement à la fin pour le retour à la ligne
    */
  }

  // --- 5. ARRÊT ---
  analogWrite(PWM1, 0);
  analogWrite(PWM2, 0);
  
  if(!myservo.attached()){
      BTSerial.print("ang:");
      BTSerial.print(robot_theta);
      BTSerial.print("  x:");          //(Ne pas décommenter sans condition quand bluetooth car sinon pas interuption pour encodeurs pendant envoie du message )
      BTSerial.print(robot_x);
      BTSerial.print("  y:");
      BTSerial.println(robot_y); // Le println uniquement à la fin pour le retour à la ligne
  }


}



void rotation(double angle_rad, int vitesse_max, String normalisation = "normalisé") { 
  
  // Normalisation de l'angle demandé (-PI à PI)
  while (angle_rad > PI && normalisation == "normalisé" ) angle_rad -= 2.0 * PI;
  while (angle_rad <= -PI && normalisation == "normalisé" ) angle_rad += 2.0 * PI;

  if (angle_rad == 0) return; // Si on demande de tourner de 0°, on ne fait rien

  double start_theta = robot_theta;
  double target_theta = start_theta + angle_rad;
  
  // Normalisation de la cible
  while (target_theta > PI && normalisation == "normalisé") target_theta -= 2.0 * PI;
  while (target_theta <= -PI && normalisation == "normalisé") target_theta += 2.0 * PI;

  // --- PARAMÈTRES DU RÉGULATEUR ---
  float Kp = 100.0;        // Force de rotation
  int vitesse_min = 25;    // Légèrement augmentée pour éviter les calages en fin de course
  double tolerance = 0.005; // Tolérance

  // --- VARIABLE POUR SOFT START ---
  float pwm_actuel = vitesse_min; 

  bool en_cours = true;

  while (en_cours) {

    if(normalisation == "normalisé") update_odometry();
    if(normalisation != "normalisé") update_odometry(normalisation);

    // Calcul de l'ERREUR
    double erreur = target_theta - robot_theta;
    
    // Normalisation de l'erreur
    while (erreur > PI && normalisation == "normalisé") erreur -= 2.0 * PI;
    while (erreur <= -PI && normalisation == "normalisé") erreur += 2.0 * PI;

    // CONDITION D'ARRÊT
    if (fabs(erreur) <= tolerance) {
      en_cours = false;
      break; 
    }

    // CALCUL DE LA COMMANDE PID
    long commande_pid = Kp * fabs(erreur);

    //  --- LE SOFT-START (ANTIPATINAGE) ---
     
    if (pwm_actuel < commande_pid) {
        pwm_actuel += 1.5; //force de l'accélération
    } else {
        // En fin de mouvement, quand le PID demande de ralentir, on obéit instantanément
        pwm_actuel = commande_pid; 
    }

    // Sécurités
    if (pwm_actuel > vitesse_max) pwm_actuel = vitesse_max; 
    if (pwm_actuel < vitesse_min) pwm_actuel = vitesse_min; 

    int commande_finale = (int)pwm_actuel;

    //  APPLICATION AUX MOTEURS
    if (erreur > 0) {
      digitalWrite(DIR1, HIGH); 
      digitalWrite(DIR2, LOW);  
    } else {
      digitalWrite(DIR1, LOW);  
      digitalWrite(DIR2, HIGH); 
    }

    analogWrite(PWM1, commande_finale);
    analogWrite(PWM2, commande_finale);

    // Laisse le temps à la rampe d'accélération de monter en douceur
    delay(4); 
    yield();
  }

  // --- FIN DE LA ROTATION (COUPURE DES MOTEURS) ---
  analogWrite(PWM1, 0);
  analogWrite(PWM2, 0);

  // ---  BOUCLE DE STABILISATION ---
  // On laisse 300 millisecondes au robot pour finir de glisser sur son élan et de mettre à jour l'odométrie !
  unsigned long temps_arret = millis();
  while (millis() - temps_arret < 300) {
      if(normalisation == "normalisé") update_odometry();
      if(normalisation != "normalisé") update_odometry(normalisation);
      delay(2); // Laisse respirer le processeur
  }

  // --- AFFICHAGE FIN DE MOUVEMENT ---
  if(!myservo.attached()){
      BTSerial.print("ang:");
      BTSerial.print(robot_theta);
      BTSerial.print("  x:"); 
      BTSerial.print(robot_x);
      BTSerial.print("  y:");
      BTSerial.println(robot_y); 
  }
}






void GO(double x,double y,int vitesse){//fonction pour mettre le CR en (x,y) en remettant le robot vers "l'avant"/parralèle à l'axe y
  double delta_x = x - robot_x;//calcule la distance à parcourir selon x
  double delta_y = y - robot_y;//calcule la distance à parcourir selon x
  
  double distance_GO = sqrt(pow(delta_x, 2) + pow(delta_y, 2));//distance à parcourir (Pythagore)
  
  if (distance_GO<=5){BTSerial.println("Robot reste fixe");}//TOLÉRANCE DE 5mm
    
  else{
    double theta_GO = atan2(delta_y, delta_x);//angle vers (x,y), atan2 prend en compte les cadrans
    
    rotation(theta_GO - robot_theta,vitesse); //tourne le robot dans la direction de la cible
    //BTSerial.println(String("Fini rotation pour aller en x =") +  x + String(" et y =") + y + String(" à vitesse : ") + vitesse);

    delay(100);
    
    tout_droit(distance_GO,vitesse); //fais avancer le robot à l'endroit voulu
    //BTSerial.println(String("Fini déplacement jusqu'à x =") + x + String(" et y =" ) + y + String(" à vitesse : ") + vitesse);

    delay(100);

    if(x==x_start && y==y_start){

      rotation(-theta_GO,vitesse); //remet le robot droit
      //BTSerial.println("Robot remis droit");

      delay(100);
    }
  }
}


// --- FONCTIONS DU STYLO ---

void penUP(){ //fonction tournant le servomoteur de sorte à monter le stylo
  int target = pos_down - 20;
  if (target < 0) {
  target = 0; // empêche de descendre sous 0° car impossible pour servo
}
  for(int i=pos;i >= target;i-=1){ 
    myservo.write(i); 
    delay(20); 
  }
  pos = target;
  delay(200);
  

  //permet de ne pas faire un à coup avec le servo lors de l'envoie du message (car interuption timer gérant servo pour gérer module bluetooth avec software serial)
  myservo.detach(); // On coupe le signal
  
  //BTSerial.println("Stylo remonté"); 
  
 


}

void penDOWN(){ //fonction tournant le servomoteur de sorte à abaisser le stylo
  
  myservo.attach(servo); // On réactive le servo
  myservo.write(pos); // On s'assure qu'il maintient bien sa position
  
  for(int i=pos;i <= pos_down;i+=1){ 
    myservo.write(i);
    delay(20);
  }
  pos = pos_down;
  delay(200);

  /*
  myservo.detach(); 
  
  BTSerial.println("Stylo baissé"); 
  
  myservo.attach(servo); 
  myservo.write(pos);

  */

}






// --- FONCTIONS DE TRAÇAGE ---

void Cercle(int vitesse){//fonction faisant tracer un cercle
  penDOWN(); //stylo baissé
  // Fait tourner le robot sur lui-même de 360 degrés (en deux fois) à vitesse 255
  rotation(2*PI, vitesse,"non");
  delay(100);
  penUP(); //stylo remonté
  //BTSerial.println("Cercle tracé");
}

void Croix(int vitesse){//fonction faisant tracer une croix
  
  //traçage du premier bras de la croix
  rotation(PI/4.0 - robot_theta, vitesse);//rotation sur 45° (horaire)
  delay(100);
  tout_droit(40.0, vitesse); // avance de 4 cm
  delay(100);
  penDOWN(); //stylo baissé
  tout_droit(-300.0, vitesse);// recule pendant 30cm pour dessiner le bras
  delay(100);
  penUP(); //stylo remonté
  tout_droit(260.0, vitesse); //avance pour remettre son centre (350-65 = 285)
  delay(100);
  
  //traçage du second bras de la croix
  rotation(-PI/2.0, vitesse);//rotation sur 90° (horaire)
  delay(100);
  tout_droit(40.0, vitesse); // avance de 4 cm
  delay(100);
  penDOWN(); //stylo baissé
  tout_droit(-300.0, vitesse);// recule pendant 30cm
  delay(100);
  penUP(); //stylo remonté
  tout_droit(260.0, vitesse); //avance pour remettre son centre
  delay(100);
  
  /*
  rotation(PI/4.0, vitesse);//rotation (anti-horaire) pour retrouver la position de départ (45+90)
  delay(100);
  rotation(PI/2.0, vitesse);
  delay(100);
  */

  //BTSerial.println("Croix tracée");
}




//----------ALGO MINIMAX------------


// --- Variables minimax ---
const int VIDE = 0;
const int HUMAIN = 1; 
const int IA = 2;     


int plateau[9]; //crée une liste représentant le plateau                           
bool monTour = false; 
char symboleIA = 'X';
char symboleHumain = 'O'; //symbole de adversaire 

int coup[2];
 
int coup_comm; // variable pour envoyer le coup au format de la communication         

// --- État de la partie ---

bool plateauPlein() {//vérifie si le plateau est plein
  for (int i = 0; i < 9; i++) {
    if (plateau[i] == VIDE) return false;//renvoie faux si trouve une case vide
  }
  return true;
}

int verifierVictoire() {//vérifie si un joueur a gagné
  static const int wins[8][3] = {//liste avec toutes les configurations de victoire
    {0, 1, 2}, {3, 4, 5}, {6, 7, 8},
    {0, 3, 6}, {1, 4, 7}, {2, 5, 8},
    {0, 4, 8}, {2, 4, 6}
  };
  for (int i = 0; i < 8; i++) {//parcourt la liste des configurations
    if (plateau[wins[i][0]] != VIDE &&//si la première case la configuration n'est pas vide
        plateau[wins[i][0]] == plateau[wins[i][1]] && //et si la première, deuxième et troisième case de la configuration a été rempli par le même joueur 
        plateau[wins[i][1]] == plateau[wins[i][2]]) {
      return plateau[wins[i][0]];//la fonction renvoie le joueur qui a rempli ces cases
    }
  }
  return VIDE;//si aucune des configurations victorieuses n'est remplie par un même joueur, la fonction renvoie vide
}



// --- Minimax Optimisé Alpha-Beta ---

int minimaxDecision() {//choix du coup avec minimax
  int meilleurScore = -1000;//crée une variable de score (basse pour qu'elle soit remplacée après)
  int meilleurCoup = -1;//crée une variable pour le coup choisi
  
  // Premier coup du robot (permet de ne pas passer par minimax et gagner beaucoup de temps)
  int coupsJoues = 0; //nombre de coups joués sur la partie
  for(int i=0; i<9; i++) if(plateau[i] != VIDE) coupsJoues++;//parcoure le plateau et compte le nombre de coups joués
  if(coupsJoues == 0) return 8; // si aucun coup n'a été joué : joue en bas à droite (optimal au premier coup et le plus proche)
  if(coupsJoues == 1) {//si joue en deuxième
    if (plateau[4] == VIDE) return 4; // si case milieu libre : joue au milieu (optimal en jouant en deuxième si milieu libre)
    else return 8; // si centre est pris : joue en bas à droite (optimal au premier coup et le plus proche)
  }

  //dans le cas où ce n'est pas le premier coup du robot
  for (int i = 0; i < 9; i++) {//pour toutes les cases du plateau 
    if (plateau[i] == VIDE) {//si la case est vide
      
      plateau[i] = IA; //si on joue ce coup (coup ficitf)
      int score = minimax(0, false, -1000, 1000); //applique minimax avec alpha = -1000 et bêta = 1000 en considérant que c'est le tour de l'adversaire
      plateau[i] = VIDE; //retire coup fictif

      if (score > meilleurScore) {//si le coup ficitf obtient un meilleur score que le meilleur coup trouvé avant
        meilleurScore = score;//remplacer le meilleur score par ce score
        meilleurCoup = i;//remplace le meilleur coup
      }
    }
  }
  return meilleurCoup;
}

int minimax(int profondeur, bool isMaximizing, int alpha, int beta) {//algorithme minimax (donne un score à un coup en supposant que chaque coup suivant ser la meilleur(selon minimax)) (fonction récursive) ; alpha : meilleur score parmi les branches qu'on peut choisir ; beta : pire score parmi les branches que peux choisir l'adversaire
  int resultat = verifierVictoire();
  
  //fin de la récursivité
  if (resultat == IA) return 10 - profondeur; //si on obtient une victoire du robot : on obtient un score positif (car profondeur<=9 car 9 cases => max 9     coups) d'autant plus grand que la victoire est rapide (càd petit profondeur)
  if (resultat == HUMAIN) return profondeur - 10; //si on obtient une victoire de l'adversaire : on obtient un score négatif (car profondeur<=9 car 9 cases   => max 9 coups) d'autant plus petit que la victoire de l'adersaire est rapide (càd petit profondeur)
  if (resultat == VIDE && plateauPlein()) return 0;//si pas de gagnant et que plateau plein => égalité : résultat neutre

  //on reste dans la récursivité
  if (isMaximizing) {//si c'est au tour du robot => cherche le meilleur score
    int bestVal = -1000; //définit valeur du meilleur coup trouvée par minimax (valeur très basse pour être remplacée dès le premier coup)
    for (int i = 0; i < 9; i++) {//parcourt toutes les cases
      if (plateau[i] == VIDE) {//si la case est vide
        plateau[i] = IA; //on applique coup fictif du robot à case
        int val = minimax(profondeur + 1, false, alpha, beta);//on applique minimax au jeu avec le coup ficitif (au tour de l'adversaire) => on trouve quel est le meilleur coup que pourrait faire l'adversaire 
        plateau[i] = VIDE;//retire le coup ficitf
        if (val > bestVal) bestVal = val;//si le score trouvé pour ce coup est meilleur que l'ancien meilleur coup : on remplace le meilleur score
        if (bestVal > alpha) alpha = bestVal;//si le meilleur score est meilleur que alpha, alpha devient ce score
        if (beta <= alpha) break; //élimine la sous-branche (c'est à nous de choisir) si celle-ci a un meilleur score que la pire (pour nous) branche (c'est à l'adversaire de choisir)  que pourrait choisir l'adversaire, car on sait que l'adversaire ne va pas prendre cette branche (car il sait qu'on prendrait cette sous-branche optimal), car il a déjà un meilleur choix ailleurs
      }
    }
    return bestVal;//renvoie le meuilleur score trouvé par minimax
  } 
  else { //si c'est au tour de l'adversaire => cherche le pire score 
    int bestVal = 1000;//définit le pire (meilleur au yeux de l'adversaire) score 
    for (int i = 0; i < 9; i++) {
      if (plateau[i] == VIDE) {
        plateau[i] = HUMAIN;//applique fictivement le coup de l'adversaire à cette case 
        int val = minimax(profondeur + 1, true, alpha, beta);//on applique minimax pour trouver le meilleur coup que pourrait jouer le robot
        plateau[i] = VIDE; //on retire le coup ficitif
        if (val < bestVal) bestVal = val;//si le coup trouvé est pire (pour le robot) que celui anciennement trouvée, on remplace le pire score (meilleur pour l'adversaire)
        if (bestVal < beta) beta = bestVal;//si le pire score(en supposant que les coups d'après sont les meilleurs) est pire encore que beta, on remplace beta par ce score
        if (beta <= alpha) break; //même chose que dans autre cas 
      }
    }
    return bestVal;//renvoie le meilleur score trouvé par minimax
  }
}




// --- Fonctions pour jouer ---

void afficherPlateau() {
  //BTSerial.println(F("\n   0 1 2")); //affiche les numéros des colonnes
  //BTSerial.println(F("  -------")); //ligne séparation avec plateau
  for (int lig = 0; lig < 3; lig++) {//sur 3 lignes (0,1,2)
    //BTSerial.print(lig); //écrit le numéro de la ligne
    //BTSerial.print(F("| "));//fait une séparation à coté
    for (int col = 0; col < 3; col++) {//sur 3 colonnes
      int index = (lig * 3) + col;//numéro de case en fonction de ligne et colonne
      char sym = '.';//variable case affichée (point si pas jouée)
      if (plateau[index] == IA) sym = symboleIA;// définit la case comme le signe du robot si le robot a joué là
      else if (plateau[index] == HUMAIN) sym = symboleHumain;//idem pour l'adversaire
      BTSerial.print(sym);//écrit la case
      BTSerial.print(F(" ")); //met un espace
    }
    BTSerial.println();//change de ligne
  }
  //BTSerial.println(F("  -------\n"));//dessous de la séparation du plateau
}


void jouerCoup(int joueur, int caseIndex) {//joue le coup
  plateau[caseIndex] = joueur;//remplace la case par le symbole du joueur 
}


// --- Fonctions pour envoyer et recevoir les coups ---

void envoyerCoupRadio(int indexCoupInterne) {//envoie le coup par radio et affiche à utilisateur coup choisi

  int lig = indexCoupInterne / 3;       // conversion ligne colonene
  int col = indexCoupInterne % 3;
  
  coup_comm = (2 - lig) + (col * 3) + 1;    //conversion format communication


  radio.stopListening();
  

  bool success = radio.write(&coup_comm, sizeof(coup_comm)); 

  if (success) {
    BTSerial.print(F("envoi OK: "));
    BTSerial.println(coup_comm);
  } else {
    BTSerial.println(F("Echec envoi radio"));
  }

  
}




bool recevoirCoupRadioSimule() {//simule la réception d'un coup au format radio
  if (BTSerial.available() > 0) {//si quelque chose a été envoyé sur le monitor 
        
    char c = BTSerial.peek();//lit le premier caractère sans le retirer
       
    if (c == 'r' || c == 'R') {//si reset
      BTSerial.read(); // retire le 'r'
      lancerNouvellePartie();
      return false;//arrête la fonction
    }

    if (!isDigit(c)) {//si c n'est pas un chiffre
      BTSerial.read(); // on retire le caractère inutile
      return false;//arrête la fonction
    }

    char char_recu = BTSerial.read(); // lit le caractère 
    int recu = char_recu - '0';       // convertion en entier mathématique
    recu=10-recu; //retourne le sens du plateau pour le voir de notre point de vue 
    delay(10); //laisse le temps à tous les autres caractères d'arriver 
        
    while(BTSerial.available() && !isDigit(BTSerial.peek()) && BTSerial.peek() != 'r') {//tant qu'il reste un caractère et que ce n'est pas un chiffre ou r 
      BTSerial.read();//retire les caractères restants
    }

      
    if (recu >= 1 && recu <= 9) {
      coup_comm = recu; // On stocke la donnée brute pour la radio
            
      BTSerial.print(F("\nsimule :"));
      BTSerial.println(coup_comm);
            
      return true;
    } else {
      BTSerial.println(F("Err:hors 1 et 9"));
    }
  }
  return false;


}




bool recevoirCoupRadio(){    // recevoir le coup par radio
  
  
  if(radio.available()){

    BTSerial.println("rad dispo");

    radio.read(&coup_comm,sizeof(coup_comm));

    coup_comm=10-coup_comm;  //conversion coup dans repère de notre robot

    if (coup_comm >= 1 && coup_comm <= 9) {
            
      BTSerial.print(F("\nradio :"));
      BTSerial.println(coup_comm); 

      return true;

    } else {
      BTSerial.println(F("Err:hors 1 et 9"));
    }
  }
  return false;


}


  


// --- Lancement de la partie ---

void resetPlateau() {//réinitialise le plateau
  for (int i = 0; i < 9; i++) {//pour chaque cases
    plateau[i] = VIDE;//rend la case vide
  }
}

void configurerPartie() {//configuration de la partie
  //BTSerial.println(F("\n----------------------------------"));
  //BTSerial.println(F("CONFIG"));
  
  // Définit quel joueur commence
  BTSerial.println(F("Qui commence?(1=Rob,2=Adv)"));//message 
  while (BTSerial.available() == 0);//attend qu'il y ait une réponse
  int choixTour = BTSerial.read() - '0';//définit le premier nombre renvoyé comme le choix du tour
  delay(10); //laisse le temps à tous les autres caractères d'arriver
  while(BTSerial.available()) BTSerial.read();//lit les caractères restant pour vider le BTSerial monitor

  if (choixTour == 1) {//si l'utilisateur envoie 1
    monTour = true;//c'est le tour du robot
    BTSerial.println(F("Rob start"));//message
  } else {//si renvoie pas 1
    monTour = false;//tour de l'adversaire
    BTSerial.println(F("Rob wait"));//message
  }

  // Choix du symbole joué par le robot
  BTSerial.println(F("symbole de Rob?(x/o)"));//message
  while (BTSerial.available() == 0);//attend qu'il y ait une réponse
  char choixSym = BTSerial.read();//lit le premier caractère et le définit comme le choix du symbole
  delay(10); //laisse le temps à tous les autres caractères d'arriver
  while(BTSerial.available()) BTSerial.read();//lit les caractères restant pour vider le BTSerial monitor

  if (choixSym == 'o' || choixSym == 'O') {//si le choix est o ou O
    symboleIA = 'O';//définit les symboles
    symboleHumain = 'X';
    //BTSerial.println(F("Rob:O"));//message
  } else {
    // Par défaut X
    symboleIA = 'X';//définit les symboles
    symboleHumain = 'O';
    //BTSerial.println(F("-> Le Robot joue les 'X'."));//message
  }
  //BTSerial.println(F("----------------------------------"));
  //BTSerial.println(F("r pour reset)"));//rapelle la touche pour reset
}

void lancerNouvellePartie() {//lancement d'une nouvelle partie
  resetPlateau();//réinitialise le plateau
  configurerPartie();//lance la configuration
  afficherPlateau(); // affiche le plateau (vide)
}

// --- Fin de partie ---


bool verifierFinDePartie() {//vérifie si la partie est finie
  int gagnant = verifierVictoire();//regarde qui gagne
  if (gagnant != VIDE || plateauPlein()) {//si il y a un gagnant ou si le plateau est plein
    afficherPlateau();//affiche le plateau
    if (gagnant == IA) BTSerial.println(F("\n*** VICTOIRE DU ROBOT ***"));//message victoire robot
    else if (gagnant == HUMAIN) BTSerial.println(F("\n*** VICTOIRE HUMAINE ***"));//idem adversaire
    else BTSerial.println(F("\n*** MATCH NUL ***"));//idem égalité
    return true;//la partie est finie
  }
  return false;//sinon renvoie que la partie n'est pas finie
}

void demanderRevanche() {//rejouer à la fin de la partie
  BTSerial.println(F("r pour rejouer"));//message
  while (true) {//s'exécute jusqu'à un return
      if (BTSerial.available()) {//si un message est envoyé
          char c = BTSerial.read();//définit le premier caractère
          if (c == 'r' || c == 'R') {//si c'est r ou R
              lancerNouvellePartie();//lance une nouvelle partie
              return;//sort de la boucle
          }
      }
  }
}








bool demanderPosition(){ // fonction permettant d'informer le robot de sa position en cas de besoin

  //BTSerial.println("position ? (x y theta) (n : pas encoder)");

  if (BTSerial.available() > 0) {

    char c = BTSerial.peek();//lit le premier caractère sans le retirer
       
    if (c == 'n' || c == 'N') {//si ne pas encoder
      BTSerial.read(); // retire le 'n'
      return false;//arrête la fonction
    }

    robot_x = BTSerial.parseFloat();


    while(BTSerial.available() && !isDigit(BTSerial.peek()) ) {//tant qu'il reste un caractère et que ce n'est pas un chiffre
      BTSerial.read();//retire les caractères restants
    }


    robot_y = BTSerial.parseFloat();


    while(BTSerial.available() && !isDigit(BTSerial.peek()) ) {//tant qu'il reste un caractère et que ce n'est pas un chiffre
      BTSerial.read();//retire les caractères restants
    }

    robot_theta = BTSerial.parseFloat();


    while(BTSerial.available() && !isDigit(BTSerial.peek()) ) {//tant qu'il reste un caractère et que ce n'est pas un chiffre
      BTSerial.read();//retire les caractères restants
    }
    return true;
  }
  return false;
}






// --- SETUP ---
void setup() {

  BTSerial.begin(9600); // Vitesse standard du Bluetooth
  
  
  
  
  
  // Définit les moteurs pins des moteurs comme des sorties
  pinMode(PWM1, OUTPUT);
  pinMode(PWM2, OUTPUT);
  pinMode(DIR1, OUTPUT);
  pinMode(DIR2, OUTPUT);
  
  // Définit les pins des encodeurs comme des entrées avec interuption
  pinMode(ENC1A, INPUT_PULLUP);
  pinMode(ENC1B, INPUT_PULLUP);
  pinMode(ENC2A, INPUT_PULLUP);
  pinMode(ENC2B, INPUT_PULLUP);

  
  myservo.write(pos_down); // met le stylo en position définie
  myservo.attach(servo);//définit servo comme un servomoteur
  //myservo.write(0);
  delay(250);
  
  penUP();
  //penDOWN();
  //penUP();
  //penDOWN();
  
  

  
  attachInterrupt(digitalPinToInterrupt(ENC1A), isr_enc1, RISING);//déclenche la fonction isr_enc à chaque fois que ENC passe de LOW à HIGH
  attachInterrupt(digitalPinToInterrupt(ENC2A), isr_enc2, RISING);//idem


  //lancerNouvellePartie();//lance une nouvelle partie


  radio.begin();
  radio.setPALevel(RF24_PA_MIN);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(108);
  
  
  //radio.setAutoAck(true); //attente du reçu
  radio.setRetries(15, 15); //définit retransmission si pas de reçu


  if (monTour == true) { //si commence
    
    radio.openWritingPipe(adresses[1]);      
    radio.openReadingPipe(1, adresses[0]); 
    radio.stopListening();
    
  } else {//si joue en deuxième
    
    radio.openWritingPipe(adresses[0]);      
    radio.openReadingPipe(1, adresses[1]); 
    radio.startListening();
  }


  Serial.setTimeout(100);


  BTSerial.println("SETUP ok");
  
  delay(1000); // pause
}
//void loop(){}


// --- LOOP ---



//--- LOOP TEST---


/*
//--- TEST PULSE_COUNT (FAIRE TOURNER ROUE) + TEST PRÉSENCE PULLUP (LAISSSER ROUE IMMOBILE ET VOIR SI PULSE_COUNT RESTE FIXE)---
void loop() {
  
  noInterrupts();//n'interompt pas le comptage
  long c1 = pulse_count_1;
  long c2 = pulse_count_2;
  interrupts();

  //affiche le comptage des impulsions
  BTSerial.print("x1  | P1: ");
  BTSerial.print(c1);                              (Ne pas décommenter quand bluetooth car sinon pas interuption pour encodeurs pendant envoie du message )
  BTSerial.print("  |  P2: ");
  BTSerial.println(c2);

  delay(200); // pause pour pas saturer le moniteur série
}


*/


/*

//---TEST UPDATE_ODOMETRY---
void loop(){
  update_odometry();//met à jour l'odométrie

  //renvoie la position du robot
  BTSerial.print(String("robot_x : ") + robot_x);                (Ne pas décommenter quand bluetooth car sinon pas interuption pour encodeurs pendant envoie du message )
  BTSerial.print(String("|  robot_y : ") + robot_y);
  BTSerial.println(String("|  robot_theta : ") + robot_theta);
  delay(800);
}
*/


/*

//---TEST VITESSE MIN ---
void loop(){


  digitalWrite(DIR1, LOW);  // Moteur 1 (Gauche) avant
  digitalWrite(DIR2, LOW);  // Moteur 2 (Droite) avant
  
  for(int i=0;i<=25;i++){

    analogWrite(PWM1, i);
    analogWrite(PWM2, i);

    BTSerial.println(i);
    

    delay(500);
    
  }

   analogWrite(PWM1, 0);
    analogWrite(PWM2, 0);

  
  for(;;){}
}
*/





/*

//---TEST TOUT_DROIT()---

void loop(){
  BTSerial.println("Nouvelle itération de LOOP");
  
  
  tout_droit(1000,50);//fait avancer le robot rectilignement
  
  
  noInterrupts();//n'interompt pas le comptage
  long c1 = pulse_count_1;
  long c2 = pulse_count_2;
  interrupts();

  //affiche le comptage des impulsions
  BTSerial.print("x1  | P1: ");
  BTSerial.print(c1);
  BTSerial.print("  |  P2: ");
  BTSerial.println(c2);
  
  for(;;){};//boucle à l'infini

  
}

*/





/*
//---TEST ROTATION()---

void loop(){
  BTSerial.println("Nouvelle itération de LOOP");
  
  
  rotation(2.0*PI,40,"non");//fait tourner le robot
  
  noInterrupts();//n'interompt pas le comptage
  long c1 = pulse_count_1;
  long c2 = pulse_count_2;
  interrupts();

  //affiche le comptage des impulsions
  BTSerial.print("x1  | P1: ");
  BTSerial.print(c1);
  BTSerial.print("  |  P2: ");
  BTSerial.println(c2);
  
  for(;;){}; //boucle à l'infini

  
}
*/





/*

//---TEST GO---
void loop(){
  BTSerial.println("Nouvelle itération de LOOP");
  
  
  GO(325,950,50);//fait aller le robot à la position souhaitée

  noInterrupts();//n'interompt pas le comptage
  long c1 = pulse_count_1;
  long c2 = pulse_count_2;
  interrupts();

  //affiche le comptage des impulsions
  BTSerial.print("x1  | P1: ");
  BTSerial.print(c1);
  BTSerial.print("  |  P2: ");
  BTSerial.println(c2);
  
  for(;;){};//boucle à l'infini

  
}
*/

/*

//---TEST STYLO---

void loop() {

  delay(3000);
  penDOWN();
  delay(3000);
  penUP();
}

*/



/*

// --- Test CROIX ---

void loop() {

  Croix(40);

  for(;;){};
  
}

*/


/*

// --- Test CERCLE ---

void loop() {

  Cercle(40);

  for(;;){};
  
}

*/




/*

//---TEST MINIMAX---
void loop() {//ATTENTION remettre nouvelle partie dans setup

  
  if (verifierFinDePartie()) {//si la partie est finie
    demanderRevanche();//propose la revanche
    return;//relance la loop
  }

// --- TOUR DU ROBOT---

  if (monTour) {
    
    BTSerial.println(F("\n..."));
    
    int indexMeilleurCoup = minimaxDecision();//stocke la décision de minimax


    
    // Stocke le coup de minimax sous format ligne colonne
    //coup[0] = indexMeilleurCoup / 3; 
    //coup[1] = indexMeilleurCoup % 3; 

    

    jouerCoup(IA, indexMeilleurCoup);//joue le coup de minimax
    afficherPlateau();//affiche le plateau

    envoyerCoupRadio(indexMeilleurCoup);//envoie le coup 

    monTour = false;//tour de l'adversaire 
    // radio.startListening(); 
  }

  // ----- TOUR DE L'ADVERSAIRE (Simulé ou Radio) -----
  
  if (recevoirCoupRadioSimule()) { //reçoit coup et si est valide


    int val = coup_comm - 1;
    int col = val / 3;
    int lig = 2 - (val % 3);
    int indexAdverse = (lig * 3) + col;
    

    if (plateau[indexAdverse] == VIDE) {//si la case choisie est vide
        jouerCoup(HUMAIN, indexAdverse);//joue le coup
        //afficherPlateau();//affiche le plateau
        monTour = true; //tour du robot
    } 
    else {
        BTSerial.println(F("ERR:Case occupee"));
    }
  }
  
  delay(100); 
}

*/



/*

//---TEST ENCODAGE POSITION---
void loop(){


  BTSerial.println("position ? (x y theta) (n : pas encoder)");


  while(!demanderPosition()){}

  BTSerial.print(String("robot_x : ") + robot_x);                
  BTSerial.print(String("|  robot_y : ") + robot_y);
  BTSerial.println(String("|  robot_theta : ") + robot_theta);



  for(;;){}

}

*/
































//----------------------FONCTION ÉVALUATION-----------------------------

//TEST 2

void loop(){
  GO(C_0,L_0,40);
  delay(250);
  Cercle(40);
  delay(250);

  
  GO(C_2,L_0,40);
  delay(250);
  Croix(40);
  delay(250);


  GO(C_2,L_2,40);
  delay(250);
  Cercle(40);
  delay(250);

  
  GO(C_0,L_2,40);
  delay(250);
  Croix(40);
  delay(250);

  GO(x_start,y_start,40);

  for(;;){}
}




/*

void loop() {//ATTENTION remettre nouvelle partie dans setup

  
  if (verifierFinDePartie()) {//si la partie est finie
    demanderRevanche();//propose la revanche
    return;//relance la loop
  }

  // --- TOUR DU ROBOT---

  if (monTour) {
    
    BTSerial.println(F("\n..."));
    
    int indexMeilleurCoup = minimaxDecision();//stocke la décision de minimax


    // Stocke le coup de minimax sous format ligne colonne
    coup[0] = indexMeilleurCoup / 3; 
    coup[1] = indexMeilleurCoup % 3; 


    jouerCoup(IA, indexMeilleurCoup);//joue le coup de minimax
    afficherPlateau();//affiche le plateau



    GO(325.0 + coup[1] * 300.0, 1550.0 - coup[0] * 300.0,50);//va au milieu de la case choisie par minimax
    if(symboleIA=='O'){Cercle(35);}//trace le symbole que joue le robot
    if(symboleIA=='X'){Croix(35);}
    GO(x_start,y_start,50);//retourne au point de départ

    

    
    envoyerCoupRadio(indexMeilleurCoup);//envoie le coup 

    monTour = false;//tour de l'adversaire 
    radio.startListening(); 

    BTSerial.println("Fin Tour");
    return;
  }

  // ----- TOUR DE L'ADVERSAIRE  -----
  
  if (recevoirCoupRadio()) { //reçoit coup et si est valide


    int val = coup_comm - 1;
    int col = val / 3;
    int lig = 2 - (val % 3);
    int indexAdverse = (lig * 3) + col;
    

    if (plateau[indexAdverse] == VIDE) {//si la case choisie est vide
      jouerCoup(HUMAIN, indexAdverse);//joue le coup
      //afficherPlateau();//affiche le plateau
      monTour = true; //tour du robot
      radio.stopListening();
    } 
    else {
      BTSerial.println(F("ERR:Case occupee"));
    }
  }

  else{

    BTSerial.println("ERR radio : simule");

    while(!radio.available()){

      if(recevoirCoupRadioSimule()) { //reçoit coup et si est valide
    
        int val = coup_comm - 1;
        int col = val / 3;
        int lig = 2 - (val % 3);
        int indexAdverse = (lig * 3) + col;

        if (plateau[indexAdverse] == VIDE) {//si la case choisie est vide
          jouerCoup(HUMAIN, indexAdverse);//joue le coup
          afficherPlateau();//affiche le plateau
          monTour = true; //tour du robot
          radio.stopListening();
          return;
        } 
        else {
          BTSerial.println(F("ERR:Case occupee"));
        }
      }
    }
  }
  delay(100); 
}

*/

