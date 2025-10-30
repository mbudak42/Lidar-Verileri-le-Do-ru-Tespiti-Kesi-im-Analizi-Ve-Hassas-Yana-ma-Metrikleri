#ifndef ANALIZ_HPP
#define ANALIZ_HPP

#include <vector>
#include <string>
#include <optional>
#include <cstddef>   // size_t
#include <cmath>     // std::hypot

// ========================
// === Veri Yapıları =====
// ========================

struct BaslikBilgisi {
    std::string zaman_damgasi; // stamp
    std::string cerceve_id;    // frame_id
};

struct TaramaVerisi {
    double aci_min = 0.0;
    double aci_max = 0.0;
    double aci_artim = 0.0;
    double zaman_artimi = 0.0;
    double tarama_suresi = 0.0;
    double menzil_min = 0.0;
    double menzil_max = 0.0;
    std::vector<double> menziller;
    std::vector<double> yogunluklar;
};

struct LidarToml {
    BaslikBilgisi baslik;
    TaramaVerisi  tarama;
};

struct Dogru {
    // ax + by + c = 0  (normal form; normalize edilecek)
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
    std::vector<size_t> ic_noktalar; // inlier indeksleri
};

// ========================
// === Sabitler/Paramlar ==
// ========================

constexpr double PI = 3.14159265358979323846;

extern double RANSAC_EPS;
extern int    RANSAC_ITER;
extern size_t MIN_INLIER_SAYI;
extern double KOSE_ACI_ALT_DEG;      // dereceler
extern double MAX_KESISIM_YARICAP;   // metre
extern std::optional<unsigned int> RNG_SEED;

// ========================
// === Fonksiyonlar =======
// ========================

bool toml_oku(const std::string& dosya_yolu, LidarToml& cikti);

void filtrele_ve_donustur(const TaramaVerisi& t,
    std::vector<double>& xs,
    std::vector<double>& ys,
    std::vector<size_t>& orijinal_indeksler,
    size_t& gecersiz_sayisi);

std::vector<Dogru> dogrulari_bul_ransac(const std::vector<double>& xs,
    const std::vector<double>& ys,
    double eps, int iter,
    size_t min_inlier);

bool kesisim_noktasi(const Dogru& d1, const Dogru& d2, double& x, double& y);

double dogrular_arasi_aci_rad(const Dogru& d1, const Dogru& d2);

void parse_args(int argc, char** argv,
    std::string& toml_path,
    double& eps,
    size_t& min_inlier,
    double& angle_min_deg,
    double& max_r,
    std::optional<unsigned int>& seed_opt);

#endif // ANALIZ_HPP
