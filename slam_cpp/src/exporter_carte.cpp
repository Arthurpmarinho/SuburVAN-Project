// exporter_carte : met une carte .pcd au format livrable (axe C).
//  - cherche le sol pres de l'origine (le capteur au debut du segment),
//  - redresse la carte : sol horizontal, sol a z = 0, z vers le haut,
//  - reduit la carte a la resolution demandee (un point moyen par voxel),
//  - ecrit un .pcd et un fichier de metadonnees .yaml (dont la transformation appliquee),
//  - option : applique la meme transformation a une trajectoire (CSV de odometrie_rapide).
// Aucune dependance externe : C++17 et la bibliotheque standard.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

using V3 = std::array<double, 3>;
using M3 = std::array<std::array<double, 3>, 3>;
struct Q4 { double x, y, z, w; };

static V3 sub(const V3 & a, const V3 & b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
static double dot(const V3 & a, const V3 & b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static V3 cross(const V3 & a, const V3 & b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
static double norme(const V3 & a) { return std::sqrt(dot(a, a)); }
static V3 mul(const M3 & R, const V3 & p)
{
  return {R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
    R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
    R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2]};
}

// Vecteur propre de la plus petite valeur propre d'une matrice symetrique 3x3 (Jacobi).
static V3 plus_petit_vecteur_propre(M3 A)
{
  M3 Vv = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  for (int it = 0; it < 60; ++it) {
    int p = 0, q = 1;
    double mx = std::fabs(A[0][1]);
    if (std::fabs(A[0][2]) > mx) { p = 0; q = 2; mx = std::fabs(A[0][2]); }
    if (std::fabs(A[1][2]) > mx) { p = 1; q = 2; mx = std::fabs(A[1][2]); }
    if (mx < 1e-15) break;
    const double th = 0.5 * std::atan2(2 * A[p][q], A[q][q] - A[p][p]);
    const double c = std::cos(th), s = std::sin(th);
    for (int k = 0; k < 3; ++k) {
      const double akp = A[k][p], akq = A[k][q];
      A[k][p] = c * akp - s * akq;
      A[k][q] = s * akp + c * akq;
    }
    for (int k = 0; k < 3; ++k) {
      const double apk = A[p][k], aqk = A[q][k];
      A[p][k] = c * apk - s * aqk;
      A[q][k] = s * apk + c * aqk;
    }
    for (int k = 0; k < 3; ++k) {
      const double vkp = Vv[k][p], vkq = Vv[k][q];
      Vv[k][p] = c * vkp - s * vkq;
      Vv[k][q] = s * vkp + c * vkq;
    }
  }
  int imin = 0;
  for (int i = 1; i < 3; ++i) if (A[i][i] < A[imin][imin]) imin = i;
  return {Vv[0][imin], Vv[1][imin], Vv[2][imin]};
}

// ---------- lecture / ecriture PCD ----------
static bool lire_pcd(const std::string & nom, std::vector<V3> & pts)
{
  std::ifstream f(nom, std::ios::binary);
  if (!f) return false;
  std::vector<std::string> champs, types;
  std::vector<int> tailles, comptes;
  std::string ligne, mode;
  size_t n = 0;
  while (std::getline(f, ligne)) {
    std::istringstream ss(ligne);
    std::string cle;
    ss >> cle;
    std::string x;
    if (cle == "FIELDS") { while (ss >> x) champs.push_back(x); }
    else if (cle == "SIZE") { while (ss >> x) tailles.push_back(std::stoi(x)); }
    else if (cle == "TYPE") { while (ss >> x) types.push_back(x); }
    else if (cle == "COUNT") { while (ss >> x) comptes.push_back(std::stoi(x)); }
    else if (cle == "POINTS") { ss >> n; }
    else if (cle == "DATA") { ss >> mode; break; }
  }
  if (champs.empty() || tailles.size() != champs.size() || types.size() != champs.size()) return false;
  if (comptes.size() != champs.size()) comptes.assign(champs.size(), 1);
  int ix = -1, iy = -1, iz = -1;
  std::vector<size_t> decal(champs.size());
  size_t pas = 0;
  for (size_t i = 0; i < champs.size(); ++i) {
    decal[i] = pas;
    pas += (size_t)tailles[i] * comptes[i];
    if (champs[i] == "x") ix = (int)i;
    if (champs[i] == "y") iy = (int)i;
    if (champs[i] == "z") iz = (int)i;
  }
  if (ix < 0 || iy < 0 || iz < 0) return false;
  pts.clear();
  pts.reserve(n);
  if (mode == "binary") {
    for (int i : {ix, iy, iz}) if (types[i] != "F" || tailles[i] != 4) return false;
    std::vector<char> buf(pas);
    for (size_t k = 0; k < n; ++k) {
      if (!f.read(buf.data(), (std::streamsize)pas)) break;
      float c[3];
      std::memcpy(&c[0], buf.data() + decal[ix], 4);
      std::memcpy(&c[1], buf.data() + decal[iy], 4);
      std::memcpy(&c[2], buf.data() + decal[iz], 4);
      if (std::isfinite(c[0]) && std::isfinite(c[1]) && std::isfinite(c[2])) {
        pts.push_back({c[0], c[1], c[2]});
      }
    }
  } else if (mode == "ascii") {
    while (std::getline(f, ligne)) {
      std::istringstream ss(ligne);
      std::vector<double> v;
      double d;
      while (ss >> d) v.push_back(d);
      if (v.size() >= champs.size()) {
        const V3 p = {v[ix], v[iy], v[iz]};
        if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2])) pts.push_back(p);
      }
    }
  } else {
    return false;
  }
  return !pts.empty();
}

static void ecrire_pcd(const std::string & nom, const std::vector<V3> & pts)
{
  std::ofstream f(nom, std::ios::binary);
  f << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\n"
    << "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH " << pts.size() << "\nHEIGHT 1\n"
    << "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << pts.size() << "\nDATA binary\n";
  for (const auto & p : pts) {
    const float c[3] = {(float)p[0], (float)p[1], (float)p[2]};
    f.write(reinterpret_cast<const char *>(c), sizeof(c));
  }
}

// ---------- sol ----------
struct Sol {
  bool trouve = false;
  V3 n = {0, 0, 1};   // normale vers le haut
  double d = 0;       // n . p = d pour les points du sol
  double inliers_pct = 0;
  double rms = 0;     // ecart quadratique des points du sol au plan (m)
  size_t candidats = 0;
};

static Sol chercher_sol(const std::vector<V3> & pts, double rayon, double zmin, double zmax,
  double seuil, int iterations)
{
  Sol s;
  std::vector<V3> c;
  for (const auto & p : pts) {
    if (std::hypot(p[0], p[1]) < rayon && p[2] > zmin && p[2] < zmax) c.push_back(p);
  }
  s.candidats = c.size();
  if (c.size() < 500) return s;
  std::mt19937 gen(0);
  if (c.size() > 60000) {
    std::shuffle(c.begin(), c.end(), gen);
    c.resize(60000);
  }
  std::uniform_int_distribution<size_t> U(0, c.size() - 1);
  const double cos35 = std::cos(35.0 * M_PI / 180.0);
  size_t meilleur = 0;
  V3 bn = {0, 0, 1};
  double bd = 0;
  for (int i = 0; i < iterations; ++i) {
    const V3 &a = c[U(gen)], &b = c[U(gen)], &e = c[U(gen)];
    V3 n = cross(sub(b, a), sub(e, a));
    const double l = norme(n);
    if (l < 1e-9) continue;
    for (auto & v : n) v /= l;
    if (n[2] < 0) for (auto & v : n) v = -v;
    if (n[2] < cos35) continue;  // le sol doit etre a moins de 35 deg de l'horizontale
    const double d = dot(n, a);
    size_t k = 0;
    for (const auto & p : c) if (std::fabs(dot(n, p) - d) < seuil) ++k;
    if (k > meilleur) { meilleur = k; bn = n; bd = d; }
  }
  if (meilleur < 100) return s;
  // affinage : moindres carres sur les points proches du meilleur plan
  std::vector<V3> in;
  for (const auto & p : c) if (std::fabs(dot(bn, p) - bd) < seuil) in.push_back(p);
  V3 m = {0, 0, 0};
  for (const auto & p : in) for (int k = 0; k < 3; ++k) m[k] += p[k] / (double)in.size();
  M3 C = {};
  for (const auto & p : in) {
    const V3 q = sub(p, m);
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) C[i][j] += q[i] * q[j];
  }
  V3 n = plus_petit_vecteur_propre(C);
  const double l = norme(n);
  for (auto & v : n) v /= l;
  if (n[2] < 0) for (auto & v : n) v = -v;
  s.n = n;
  s.d = dot(n, m);
  double ss = 0;
  for (const auto & p : in) { const double r = dot(n, p) - s.d; ss += r * r; }
  s.rms = std::sqrt(ss / (double)in.size());
  s.inliers_pct = 100.0 * (double)in.size() / (double)c.size();
  s.trouve = true;
  return s;
}

// Rotation minimale qui envoie n sur +z (Rodrigues).
static M3 rotation_vers_z(const V3 & n)
{
  M3 R = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  const V3 a = {n[1], -n[0], 0};  // n x z
  const double s = norme(a);
  if (s < 1e-12) return R;
  const double c = std::max(-1.0, std::min(1.0, n[2]));
  const V3 k = {a[0] / s, a[1] / s, a[2] / s};
  const M3 K = {{{0, -k[2], k[1]}, {k[2], 0, -k[0]}, {-k[1], k[0], 0}}};
  const double sn = s, one_c = 1.0 - c;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double K2 = 0;
      for (int l = 0; l < 3; ++l) K2 += K[i][l] * K[l][j];
      R[i][j] += sn * K[i][j] + one_c * K2;
    }
  }
  return R;
}

static Q4 quat_depuis_matrice(const M3 & R)
{
  Q4 q;
  const double tr = R[0][0] + R[1][1] + R[2][2];
  if (tr > 0) {
    const double s = std::sqrt(tr + 1.0) * 2;
    q = {(R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s, 0.25 * s};
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    const double s = std::sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
    q = {0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s, (R[2][1] - R[1][2]) / s};
  } else if (R[1][1] > R[2][2]) {
    const double s = std::sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
    q = {(R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s, (R[0][2] - R[2][0]) / s};
  } else {
    const double s = std::sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
    q = {(R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s, (R[1][0] - R[0][1]) / s};
  }
  return q;
}

static Q4 quat_mul(const Q4 & a, const Q4 & b)
{
  return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

// ---------- reduction par voxel (point moyen) ----------
static uint64_t cle_voxel(const V3 & p, double leaf)
{
  const int64_t ix = (int64_t)std::floor(p[0] / leaf) + 1048576;
  const int64_t iy = (int64_t)std::floor(p[1] / leaf) + 1048576;
  const int64_t iz = (int64_t)std::floor(p[2] / leaf) + 1048576;
  return ((uint64_t)(ix & 0x1FFFFF) << 42) | ((uint64_t)(iy & 0x1FFFFF) << 21) |
         (uint64_t)(iz & 0x1FFFFF);
}

static std::vector<V3> reduire(const std::vector<V3> & pts, double leaf)
{
  struct Acc { double s[3] = {0, 0, 0}; int n = 0; };
  std::unordered_map<uint64_t, Acc> m;
  m.reserve(pts.size() / 2);
  for (const auto & p : pts) {
    Acc & a = m[cle_voxel(p, leaf)];
    for (int k = 0; k < 3; ++k) a.s[k] += p[k];
    ++a.n;
  }
  std::vector<V3> out;
  out.reserve(m.size());
  for (const auto & kv : m) {
    out.push_back({kv.second.s[0] / kv.second.n, kv.second.s[1] / kv.second.n,
        kv.second.s[2] / kv.second.n});
  }
  std::sort(out.begin(), out.end());  // sortie reproductible
  return out;
}

static std::string maintenant()
{
  const std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M", std::localtime(&t));
  return buf;
}

static void usage()
{
  std::cout <<
    "Usage: exporter_carte [options] <entree.pcd> <sortie.pcd>\n"
    "  --voxel 0.5          resolution de la carte livree (m)\n"
    "  --rayon-sol 40       zone autour de l'origine ou chercher le sol (m)\n"
    "  --z-min -4 --z-max -0.5   hauteurs (repere du capteur) ou chercher le sol (m)\n"
    "  --seuil-sol 0.12     epaisseur de sol toleree (m)\n"
    "  --trajectoire f.csv --segment N   applique la meme transformation a la trajectoire\n"
    "Ecrit <sortie.pcd>, <sortie>.yaml et, avec --trajectoire, <sortie>_trajectoire.csv\n";
}

int main(int argc, char ** argv)
{
  double voxel = 0.5, rayon = 40.0, zmin = -4.0, zmax = -0.5, seuil = 0.12;
  std::string traj_in;
  int segment = -1;
  std::vector<std::string> pos;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto suivant = [&]() -> std::string {
          if (i + 1 >= argc) throw std::runtime_error("valeur manquante apres " + a);
          return argv[++i];
        };
      if (a == "--voxel") voxel = std::stod(suivant());
      else if (a == "--rayon-sol") rayon = std::stod(suivant());
      else if (a == "--z-min") zmin = std::stod(suivant());
      else if (a == "--z-max") zmax = std::stod(suivant());
      else if (a == "--seuil-sol") seuil = std::stod(suivant());
      else if (a == "--trajectoire") traj_in = suivant();
      else if (a == "--segment") segment = std::stoi(suivant());
      else if (a == "-h" || a == "--help") { usage(); return 0; }
      else if (a.rfind("--", 0) == 0) throw std::runtime_error("option inconnue : " + a);
      else pos.push_back(a);
    }
  } catch (const std::exception & e) {
    std::cerr << "Erreur : " << e.what() << std::endl;
    usage();
    return 1;
  }
  if (pos.size() != 2 || voxel <= 0) { usage(); return 1; }
  if (!traj_in.empty() && segment < 0) {
    std::cerr << "--trajectoire demande aussi --segment N" << std::endl;
    return 1;
  }

  std::vector<V3> pts;
  if (!lire_pcd(pos[0], pts)) {
    std::cerr << "Lecture impossible : " << pos[0] << std::endl;
    return 2;
  }
  std::cout << "Carte lue : " << pts.size() << " points" << std::endl;

  const Sol sol = chercher_sol(pts, rayon, zmin, zmax, seuil, 600);
  if (!sol.trouve) {
    std::cerr << "Sol introuvable (" << sol.candidats << " points candidats). Rien n'est ecrit.\n"
              << "Essayez --rayon-sol, --z-min ou --z-max." << std::endl;
    return 3;
  }
  const double tilt = std::acos(std::max(-1.0, std::min(1.0, sol.n[2]))) * 180.0 / M_PI;
  const double hauteur = -sol.d;
  std::cout << "Sol : inclinaison " << std::fixed << std::setprecision(1) << tilt
            << " deg, capteur a " << std::setprecision(2) << hauteur << " m, "
            << std::setprecision(0) << sol.inliers_pct << " % de points du sol, epaisseur "
            << std::setprecision(3) << sol.rms << " m" << std::endl;
  if (sol.inliers_pct < 10.0 || tilt > 15.0 || hauteur < 0.3) {
    std::cerr << "ATTENTION : sol peu fiable (inliers < 10 %, inclinaison > 15 deg ou hauteur < 0,3 m)."
              << std::endl;
  }

  const M3 R = rotation_vers_z(sol.n);
  const V3 t = {0, 0, -sol.d};  // apres rotation le sol est a z = d ; on le ramene a 0
  std::vector<V3> sortie;
  sortie.reserve(pts.size());
  for (const auto & p : pts) {
    const V3 r = mul(R, p);
    sortie.push_back({r[0] + t[0], r[1] + t[1], r[2] + t[2]});
  }
  sortie = reduire(sortie, voxel);

  V3 mn = sortie[0], mx = sortie[0];
  for (const auto & p : sortie) {
    for (int k = 0; k < 3; ++k) { mn[k] = std::min(mn[k], p[k]); mx[k] = std::max(mx[k], p[k]); }
  }
  ecrire_pcd(pos[1], sortie);

  const std::string base = pos[1].size() > 4 && pos[1].substr(pos[1].size() - 4) == ".pcd"
    ? pos[1].substr(0, pos[1].size() - 4) : pos[1];
  {
    std::ofstream y(base + ".yaml");
    y << std::setprecision(9);
    y << "# Metadonnees de la carte " << pos[1] << "\n"
      << "source: " << pos[0] << "\n"
      << "date: \"" << maintenant() << "\"\n"
      << "outil: exporter_carte v1\n"
      << "repere: \"x,y horizontaux, origine = capteur au debut du segment ; z vertical vers le haut, sol a z = 0\"\n"
      << "resolution_m: " << voxel << "\n"
      << "points_entree: " << pts.size() << "\n"
      << "points_sortie: " << sortie.size() << "\n"
      << "sol_conserve: true\n"
      << "hauteur_capteur_m: " << hauteur << "\n"
      << "inclinaison_corrigee_deg: " << tilt << "\n"
      << "sol_points_pct: " << sol.inliers_pct << "\n"
      << "epaisseur_sol_m: " << sol.rms << "\n"
      << "boite_m: {x_min: " << mn[0] << ", x_max: " << mx[0] << ", y_min: " << mn[1]
      << ", y_max: " << mx[1] << ", z_min: " << mn[2] << ", z_max: " << mx[2] << "}\n"
      << "# p_nouveau = R * p_ancien + t (p_ancien : repere du capteur au debut du segment)\n"
      << "R: [[" << R[0][0] << ", " << R[0][1] << ", " << R[0][2] << "], ["
      << R[1][0] << ", " << R[1][1] << ", " << R[1][2] << "], ["
      << R[2][0] << ", " << R[2][1] << ", " << R[2][2] << "]]\n"
      << "t: [" << t[0] << ", " << t[1] << ", " << t[2] << "]\n";
  }

  if (!traj_in.empty()) {
    std::ifstream f(traj_in);
    if (!f) { std::cerr << "Trajectoire illisible : " << traj_in << std::endl; return 2; }
    std::ofstream o(base + "_trajectoire.csv");
    const Q4 qR = quat_depuis_matrice(R);
    std::string ligne;
    std::getline(f, ligne);  // en-tete
    const bool avec_quat = ligne.find("qx") != std::string::npos;
    o << "segment,t_s,x,y,z" << (avec_quat ? ",qx,qy,qz,qw,degrade" : "") << "\n";
    size_t n = 0;
    o << std::fixed;
    while (std::getline(f, ligne)) {
      std::vector<std::string> c;
      std::stringstream ss(ligne);
      std::string x;
      while (std::getline(ss, x, ',')) c.push_back(x);
      if (c.size() < 5 || std::stoi(c[0]) != segment) continue;
      const V3 p = {std::stod(c[2]), std::stod(c[3]), std::stod(c[4])};
      const V3 r = mul(R, p);
      o << c[0] << "," << c[1] << "," << std::setprecision(6) << r[0] + t[0] << ","
        << r[1] + t[1] << "," << r[2] + t[2];
      if (avec_quat && c.size() >= 10) {
        const Q4 q = quat_mul(qR, {std::stod(c[5]), std::stod(c[6]), std::stod(c[7]), std::stod(c[8])});
        o << "," << q.x << "," << q.y << "," << q.z << "," << q.w << "," << c[9];
      }
      o << "\n";
      ++n;
    }
    std::cout << "Trajectoire : " << n << " poses ecrites dans " << base << "_trajectoire.csv"
              << std::endl;
  }

  std::cout << "Carte livree : " << sortie.size() << " points (voxel " << voxel << " m) -> "
            << pos[1] << " et " << base << ".yaml" << std::endl;
  return 0;
}
