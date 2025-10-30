#include "analiz.hpp"

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <cctype>
#include <cmath>
#include <random>
#include <limits>
#include <algorithm>
#include <vector>
#include <optional>

// ============================
// === Global Parametreler ====
// ============================
double RANSAC_EPS = 0.03;
int    RANSAC_ITER = 1500;
size_t MIN_INLIER_SAYI = 8;
double KOSE_ACI_ALT_DEG = 60.0;
double MAX_KESISIM_YARICAP = 5.0;
std::optional<unsigned int> RNG_SEED;

// ============================
// === Yardımcı Fonksiyonlar ===
// ============================

static inline void kirp(std::string& s) {
    size_t i = 0, j = s.size();
    while (i < j && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
    while (j > i && std::isspace(static_cast<unsigned char>(s[j - 1]))) --j;
    s = s.substr(i, j - i);
}

static inline void yorum_sil(std::string& s) {
    auto pos = s.find('#');
    if (pos != std::string::npos) s.erase(pos);
}

static inline bool anahtar_deger_ayir(const std::string& satir, std::string& anahtar, std::string& deger) {
    auto pos = satir.find('=');
    if (pos == std::string::npos) return false;
    anahtar = satir.substr(0, pos);
    deger = satir.substr(pos + 1);
    kirp(anahtar); kirp(deger);
    return !anahtar.empty();
}

static inline std::string tirnak_sil(const std::string& s) {
    if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\'')))
        return s.substr(1, s.size() - 2);
    return s;
}

static bool dizi_satirlarini_topla(std::ifstream& dosya, std::string ilk_satir, std::string& tam_dizi) {
    tam_dizi = ilk_satir;
    while (tam_dizi.find(']') == std::string::npos) {
        std::string s;
        if (!std::getline(dosya, s)) return false;
        yorum_sil(s); kirp(s);
        if (s.empty()) continue;
        tam_dizi += " " + s;
    }
    return true;
}

static std::vector<double> dizi_ciftleri_coz(const std::string& ham) {
    std::vector<double> sonuc;
    std::string icerik = ham;
    auto lb = icerik.find('[');
    auto rb = icerik.rfind(']');
    if (lb != std::string::npos && rb != std::string::npos && rb > lb)
        icerik = icerik.substr(lb + 1, rb - lb - 1);

    std::stringstream ss(icerik);
    std::string parca;
    while (std::getline(ss, parca, ',')) {
        kirp(parca);
        if (parca.empty()) continue;
        try { sonuc.push_back(std::stod(parca)); }
        catch (...) {}
    }
    return sonuc;
}

// ============================
// === TOML OKUMA =============
// ============================

bool toml_oku(const std::string& dosya_yolu, LidarToml& cikti) {
    std::ifstream dosya(dosya_yolu);
    if (!dosya) {
        std::cerr << "[HATA] Dosya acilamadi: " << dosya_yolu << "\n";
        return false;
    }

    enum Bolum { HICBIRI, HEADER, SCAN };
    Bolum bolum = HICBIRI;
    std::string satir;

    while (std::getline(dosya, satir)) {
        yorum_sil(satir); kirp(satir);
        if (satir.empty()) continue;

        if (satir == "[header]") { bolum = HEADER; continue; }
        if (satir == "[scan]") { bolum = SCAN;   continue; }

        if (bolum == SCAN && (satir.rfind("ranges", 0) == 0 || satir.rfind("intensities", 0) == 0)) {
            std::string anahtar, deger;
            if (!anahtar_deger_ayir(satir, anahtar, deger)) continue;

            if (deger.find(']') == std::string::npos) {
                std::string tam_dizi_satiri;
                if (!dizi_satirlarini_topla(dosya, deger, tam_dizi_satiri)) {
                    std::cerr << "[HATA] Dizi kapanisi bulunamadi: " << anahtar << "\n";
                    return false;
                }
                deger = tam_dizi_satiri;
            }

            if (anahtar == "ranges")           cikti.tarama.menziller = dizi_ciftleri_coz(deger);
            else if (anahtar == "intensities") cikti.tarama.yogunluklar = dizi_ciftleri_coz(deger);
            continue;
        }

        std::string anahtar, deger;
        if (!anahtar_deger_ayir(satir, anahtar, deger)) continue;

        if (bolum == HEADER) {
            if (anahtar == "stamp")            cikti.baslik.zaman_damgasi = tirnak_sil(deger);
            else if (anahtar == "frame_id")    cikti.baslik.cerceve_id = tirnak_sil(deger);
        }
        else if (bolum == SCAN) {
            try {
                if (anahtar == "angle_min")        cikti.tarama.aci_min = std::stod(deger);
                else if (anahtar == "angle_max")   cikti.tarama.aci_max = std::stod(deger);
                else if (anahtar == "angle_increment") cikti.tarama.aci_artim = std::stod(deger);
                else if (anahtar == "time_increment")  cikti.tarama.zaman_artimi = std::stod(deger);
                else if (anahtar == "scan_time")       cikti.tarama.tarama_suresi = std::stod(deger);
                else if (anahtar == "range_min")       cikti.tarama.menzil_min = std::stod(deger);
                else if (anahtar == "range_max")       cikti.tarama.menzil_max = std::stod(deger);
            }
            catch (...) {
                std::cerr << "[Uyari] Donusum hatasi: " << anahtar << " = " << deger << "\n";
            }
        }
    }

    if (cikti.tarama.menziller.empty()) {
        std::cerr << "[HATA] ranges dizisi bos.\n";
        return false;
    }
    if (std::abs(cikti.tarama.aci_artim) < 1e-12) {
        std::cerr << "[HATA] angle_increment sifir.\n";
        return false;
    }
    return true;
}

// ============================
// === FİLTRELE + DÖNÜŞÜM ====
// ============================

static inline bool gecerli_menzil(double r, const TaramaVerisi& t) {
    return (std::isfinite(r) && r > t.menzil_min && r < t.menzil_max);
}

void filtrele_ve_donustur(const TaramaVerisi& t,
    std::vector<double>& xs,
    std::vector<double>& ys,
    std::vector<size_t>& orijinal_indeksler,
    size_t& gecersiz_sayisi) {
    xs.clear(); ys.clear(); orijinal_indeksler.clear();
    gecersiz_sayisi = 0;
    const size_t n = t.menziller.size();
    xs.reserve(n); ys.reserve(n); orijinal_indeksler.reserve(n);

    for (size_t i = 0; i < n; ++i) {
        const double r = t.menziller[i];
        if (!gecerli_menzil(r, t)) { ++gecersiz_sayisi; continue; }
        const double aci = t.aci_min + i * t.aci_artim;
        xs.push_back(r * std::cos(aci));
        ys.push_back(r * std::sin(aci));
        orijinal_indeksler.push_back(i);
    }
}

// ============================
// === DOĞRU / PCA / RANSAC ===
// ============================

static inline void dogru_normalize(Dogru& d) {
    const double n = std::hypot(d.a, d.b);
    if (n > 0) { d.a /= n; d.b /= n; d.c /= n; }
    // Yönü kararlı tut: (a>0) veya (a≈0 ve b>=0)
    if (d.a < -1e-12 || (std::abs(d.a) < 1e-12 && d.b < 0)) {
        d.a = -d.a; d.b = -d.b; d.c = -d.c;
    }
}

static inline bool iki_noktadan_dogru(double x1, double y1, double x2, double y2, Dogru& d) {
    if (std::hypot(x2 - x1, y2 - y1) < 1e-12) return false;
    const double dx = x2 - x1, dy = y2 - y1;
    d.a = -dy; d.b = dx; d.c = -(d.a * x1 + d.b * y1);
    dogru_normalize(d);
    return true;
}

static inline double nokta_dogrudan_mesafe(double x, double y, const Dogru& d) {
    return std::abs(d.a * x + d.b * y + d.c); // a,b birim normal ⇒ payda 1
}

static Dogru pca_refit_line(const std::vector<double>& xs,
    const std::vector<double>& ys,
    const std::vector<size_t>& inliers) {
    Dogru d{};
    if (inliers.size() < 2) return d;

    double mx = 0.0, my = 0.0;
    for (auto i : inliers) { mx += xs[i]; my += ys[i]; }
    mx /= inliers.size(); my /= inliers.size();

    double Sxx = 0.0, Sxy = 0.0, Syy = 0.0;
    for (auto i : inliers) {
        const double dx = xs[i] - mx;
        const double dy = ys[i] - my;
        Sxx += dx * dx; Sxy += dx * dy; Syy += dy * dy;
    }

    const double tr = Sxx + Syy;
    const double det = Sxx * Syy - Sxy * Sxy;
    const double disc = std::max(0.0, (tr * tr) / 4.0 - det);
    const double lambda_min = tr / 2.0 - std::sqrt(disc);

    double evx = Sxx - lambda_min;
    double evy = Sxy;
    if (std::hypot(evx, evy) < 1e-12) { evx = -Sxy; evy = Syy - lambda_min; }
    if (std::hypot(evx, evy) < 1e-12) { evx = 1.0; evy = 0.0; }

    const double norm = std::hypot(evx, evy);
    d.a = evx / norm; d.b = evy / norm; d.c = -(d.a * mx + d.b * my);
    dogru_normalize(d);
    d.ic_noktalar = inliers;
    return d;
}

static Dogru ransac_bir_dogru(const std::vector<double>& xs,
    const std::vector<double>& ys,
    double eps, int iter,
    const std::vector<size_t>& aday,
    std::vector<size_t>& inlier_out,
    std::mt19937& rng) {
    Dogru en_iyi{};
    size_t en_iyi_sayi = 0;
    inlier_out.clear();

    if (aday.size() < 2) return en_iyi;
    std::uniform_int_distribution<size_t> dist(0, aday.size() - 1);

    for (int k = 0; k < iter; ++k) {
        size_t i1 = dist(rng), i2 = dist(rng);
        if (i1 == i2) continue;

        Dogru d;
        if (!iki_noktadan_dogru(xs[aday[i1]], ys[aday[i1]], xs[aday[i2]], ys[aday[i2]], d))
            continue;

        size_t say = 0;
        for (size_t idx : aday)
            if (nokta_dogrudan_mesafe(xs[idx], ys[idx], d) < eps) ++say;

        if (say > en_iyi_sayi) { en_iyi_sayi = say; en_iyi = d; }
    }

    if (en_iyi_sayi > 0) {
        for (size_t idx : aday)
            if (nokta_dogrudan_mesafe(xs[idx], ys[idx], en_iyi) < eps)
                inlier_out.push_back(idx);
        en_iyi = pca_refit_line(xs, ys, inlier_out);
    }
    return en_iyi;
}

std::vector<Dogru> dogrulari_bul_ransac(const std::vector<double>& xs,
    const std::vector<double>& ys,
    double eps, int iter,
    size_t min_inlier) {
    std::vector<Dogru> dogrular;
    const size_t n = xs.size();
    if (n < min_inlier) return dogrular;

    std::vector<char> kullanildi(n, 0);

    std::mt19937 rng;
    if (RNG_SEED) rng.seed(*RNG_SEED);
    else { std::random_device rd; rng.seed(rd()); }

    while (true) {
        std::vector<size_t> aday;
        aday.reserve(n);
        for (size_t i = 0; i < n; ++i) if (!kullanildi[i]) aday.push_back(i);

        if (aday.size() < min_inlier) break;

        const long long m = static_cast<long long>(aday.size());
        const long long maxIter = (m * (m - 1)) / 2; // tüm çiftler
        const int iter_cap = static_cast<int>(std::min<long long>(iter, std::max<long long>(1, maxIter)));

        std::vector<size_t> inliers;
        Dogru d = ransac_bir_dogru(xs, ys, eps, iter_cap, aday, inliers, rng);

        if (inliers.size() < min_inlier) break;

        dogrular.push_back(d);
        for (auto idx : inliers) kullanildi[idx] = 1;
    }

    return dogrular;
}

// ============================
// === GEOMETRİ ===============
// ============================

bool kesisim_noktasi(const Dogru& d1, const Dogru& d2, double& x, double& y) {
    const double det = d1.a * d2.b - d2.a * d1.b; // = sin(theta) (a,b birim normal)
    if (std::abs(det) < 1e-6) return false;       // daha makul eşik
    x = (d1.b * d2.c - d2.b * d1.c) / det;
    y = (d2.a * d1.c - d1.a * d2.c) / det;
    return true;
}

double dogrular_arasi_aci_rad(const Dogru& d1, const Dogru& d2) {
    const double dot = d1.a * d2.a + d1.b * d2.b;
    const double n1 = std::hypot(d1.a, d1.b);
    const double n2 = std::hypot(d2.a, d2.b);
    if (n1 == 0.0 || n2 == 0.0) return 0.0;

    const double cosang = std::clamp(dot / (n1 * n2), -1.0, 1.0);
    double ang = std::acos(cosang);
    if (ang > PI / 2) ang = PI - ang; // keskin açıyı tercih et
    return ang;
}

// ============================
// === ARGÜMAN ÇÖZÜMLEME =====
// ============================

void parse_args(int argc, char** argv,
    std::string& toml_path,
    double& eps,
    size_t& min_inlier,
    double& angle_min_deg,
    double& max_r,
    std::optional<unsigned int>& seed_opt) {
    if (argc >= 2 && argv[1][0] != '-') toml_path = argv[1];

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](int n) { return (i + n) < argc; };

        if (a == "--toml" && need(1)) toml_path = argv[++i];
        else if (a == "--eps" && need(1)) eps = std::stod(argv[++i]);
        else if (a == "--min-inlier" && need(1)) min_inlier = static_cast<size_t>(std::stoll(argv[++i]));
        else if (a == "--angle-min-deg" && need(1)) angle_min_deg = std::stod(argv[++i]);
        else if (a == "--max-r" && need(1)) max_r = std::stod(argv[++i]);
        else if (a == "--seed" && need(1)) seed_opt = static_cast<unsigned int>(std::stoul(argv[++i]));
    }
}
