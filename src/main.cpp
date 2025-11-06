#include <SFML/Graphics.hpp>
#include <SFML/Config.hpp>
#include <iostream>
#include <string>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <filesystem>
#include <vector>
#include <cstdlib>
#include <cstdio>

#include "analiz.hpp"

#define STR2(x) #x
#define STR(x) STR2(x)
#pragma message ("[SFML] Version detected: " STR(SFML_VERSION_MAJOR) "." STR(SFML_VERSION_MINOR) "." STR(SFML_VERSION_PATCH))

// — Görünüm —
constexpr float M2PX = 120.f;
constexpr int WIDTH = 1000;
constexpr int HEIGHT = 800;

static inline sf::Vector2f worldToScreen(double x, double y) {
    return { WIDTH / 2.f + static_cast<float>(x * M2PX),
             HEIGHT / 2.f - static_cast<float>(y * M2PX) };
}

// — Linkler (1..5) —
static const char* PDF_LINKLERI[5] = {
    "http://abilgisayar.kocaeli.edu.tr/lidar1.toml",
    "http://abilgisayar.kocaeli.edu.tr/lidar2.toml",
    "http://abilgisayar.kocaeli.edu.tr/lidar3.toml",
    "http://abilgisayar.kocaeli.edu.tr/lidar4.toml",
    "http://abilgisayar.kocaeli.edu.tr/lidar5.toml"
};

// — İndirme —
static bool indir_ve_kullan(int secim, std::string& yol_cikis) {
    if (secim < 1 || secim > 5) return false;
    std::filesystem::create_directories("data");
    std::string hedef = "data/lidar" + std::to_string(secim) + ".toml";
    std::string cmd = "curl -L -f -sS \"" + std::string(PDF_LINKLERI[secim - 1]) + "\" -o \"" + hedef + "\"";
    int code = std::system(cmd.c_str());
    bool ok = (code == 0);
    if (ok) {
        try { ok = std::filesystem::exists(hedef) && std::filesystem::file_size(hedef) > 0; }
        catch (...) { ok = false; }
    }
    if (ok) { yol_cikis = hedef; return true; }
    return false;
}

int main(int argc, char** argv) {
    if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
        std::cout <<
            "Kullanim:\n"
            "  app [toml_yolu] [--toml F] [--eps E] [--min-inlier N]\n"
            "      [--angle-min-deg D] [--max-r R] [--seed S]\n";
        return 0;
    }

    // — Parametreler —
    std::string dosya_yolu = "data/Ornek.toml";
    parse_args(argc, argv, dosya_yolu,
        RANSAC_EPS, MIN_INLIER_SAYI,
        KOSE_ACI_ALT_DEG, MAX_KESISIM_YARICAP);

    // — Seçim (1..5) —
    {
        std::cout << "\nIndirme icin 1..5 gir (ENTER=atla): ";
        std::string girdi; std::getline(std::cin, girdi);
        if (!girdi.empty()) {
            try {
                int secim = std::stoi(girdi);
                std::string indirilen;
                if (indir_ve_kullan(secim, indirilen)) {
                    std::cout << "[Indirme] Basarili: " << indirilen << "\n";
                    dosya_yolu = indirilen;
                }
                else {
                    std::cout << "[Indirme] Basarisiz/gecersiz. Varsayilan: " << dosya_yolu << "\n";
                }
            }
            catch (...) {
                std::cout << "[Indirme] Gecersiz giris. Varsayilan: " << dosya_yolu << "\n";
            }
        }
        else {
            std::cout << "[Indirme] Atlandi. Dosya: " << dosya_yolu << "\n";
        }
    }

    // — Dosya okuma (+yedek) —
    LidarToml veri;
    if (!toml_oku(dosya_yolu, veri)) {
        std::cerr << "[HATA] TOML okunamadi (" << dosya_yolu << "), yedek deneniyor...\n";
        if (dosya_yolu != "data/Ornek.toml" && toml_oku("data/Ornek.toml", veri)) {
            dosya_yolu = "data/Ornek.toml";
            std::cerr << "[Bilgi] Yedek dosya okundu: " << dosya_yolu << "\n";
        }
        else {
            return 1;
        }
    }

    // — Polar → XY —
    std::vector<double> xs, ys;
    std::vector<size_t> orijinal_indeksler;
    size_t gecersiz_sayisi = 0;
    filtrele_ve_donustur(veri.tarama, xs, ys, orijinal_indeksler, gecersiz_sayisi);

    std::cout << "[Durum] menzil_toplam=" << veri.tarama.menziller.size()
        << ", gecerli=" << xs.size()
        << ", gecersiz=" << gecersiz_sayisi << "\n";
    if (xs.size() < MIN_INLIER_SAYI) {
        std::cout << "[Uyari] Gecerli nokta sayisi yetersiz.\n"; return 0;
    }

    // — RANSAC —
    auto dogrular = dogrulari_bul_ransac(xs, ys, RANSAC_EPS, RANSAC_ITER, MIN_INLIER_SAYI);
    std::cout << "[RANSAC] bulunan_dogru_sayisi=" << dogrular.size() << "\n";

    // — Köşe bul —
    struct Kose { double x, y, aci_deg, r; size_t i, j; double skor; };
    std::vector<Kose> secilen_koseler;
    size_t kose_say = 0;
    double en_skor = -1.0, en_x = 0.0, en_y = 0.0, en_aci = 0.0, en_r = 0.0;
    size_t en_i = (size_t)-1, en_j = (size_t)-1;

    for (size_t i = 0; i < dogrular.size(); ++i) {
        for (size_t j = i + 1; j < dogrular.size(); ++j) {
            double aci_deg = dogrular_arasi_aci_rad(dogrular[i], dogrular[j]) * 180.0 / PI;
            if (aci_deg < KOSE_ACI_ALT_DEG) continue;

            double xk, yk;
            if (!kesisim_noktasi(dogrular[i], dogrular[j], xk, yk)) continue;

            double r = std::hypot(xk, yk);
            if (r > MAX_KESISIM_YARICAP) continue;

            double skor = (double)dogrular[i].ic_noktalar.size() * (double)dogrular[j].ic_noktalar.size();
            ++kose_say;
            secilen_koseler.push_back({ xk, yk, aci_deg, r, i, j, skor });

            if (skor > en_skor) {
                en_skor = skor; en_x = xk; en_y = yk; en_aci = aci_deg; en_r = r; en_i = i; en_j = j;
            }
        }
    }

    std::cout << "[Kose] raporlanan_kose_sayisi=" << kose_say << "\n";
    if (en_skor >= 0.0)
        std::cout << "[SECIM] D" << en_i << " x D" << en_j
        << " | (" << en_x << ", " << en_y << ") | aci=" << en_aci
        << "° | r=" << en_r << " m | skor=" << en_skor << "\n";

    // — CSV —
    std::filesystem::create_directories("ciktilar");
    {
        std::ofstream csv("ciktilar/ozet.csv");
        csv << "menzil_toplam,gecerli,gecersiz,bulunan_dogru_sayisi,kose_sayisi";
        if (en_skor >= 0.0) csv << ",en_x,en_y,en_aci_deg,en_r,en_skor";
        csv << "\n" << veri.tarama.menziller.size() << ',' << xs.size() << ','
            << gecersiz_sayisi << ',' << dogrular.size() << ',' << secilen_koseler.size();
        if (en_skor >= 0.0)
            csv << ',' << std::fixed << std::setprecision(6)
            << en_x << ',' << en_y << ',' << en_aci << ',' << en_r << ',' << en_skor;
        csv << '\n';
    }
    {
        std::ofstream csv("ciktilar/koseler.csv");
        csv << "i,j,x,y,aci_deg,r,skor\n";
        csv << std::fixed << std::setprecision(6);
        for (auto& k : secilen_koseler)
            csv << k.i << ',' << k.j << ',' << k.x << ',' << k.y << ','
            << k.aci_deg << ',' << k.r << ',' << k.skor << '\n';
    }

    // — Pencere —
    sf::ContextSettings s; s.antialiasingLevel = 8;
    sf::RenderWindow window(sf::VideoMode(WIDTH, HEIGHT), "LIDAR - RANSAC Gorsellestirme", sf::Style::Default, s);
    window.setFramerateLimit(60);

    sf::Font font;
    if (!font.loadFromFile("assets/arial.ttf")) {
        if (!font.loadFromFile("C:/Windows/Fonts/arial.ttf"))
            std::cerr << "[Uyari] Font yuklenemedi.\n";
    }

    bool screenshot_alindi = false;

    // — Doğru segmentleri —
    struct Seg { sf::Vector2f p1, p2; };
    std::vector<Seg> cizgi_seg(dogrular.size());

    auto hazirla_cizgi = [&](size_t di) {
        const auto& d = dogrular[di];
        const double tx = -d.b, ty = d.a;
        const double s_pad = 0.03;

        if (!d.ic_noktalar.empty()) {
            double smin = xs[d.ic_noktalar[0]] * tx + ys[d.ic_noktalar[0]] * ty;
            double smax = smin;
            for (size_t idx : d.ic_noktalar) {
                double s = xs[idx] * tx + ys[idx] * ty;
                if (s < smin) smin = s;
                if (s > smax) smax = s;
            }
            for (const auto& k : secilen_koseler) {
                if (k.i == di || k.j == di) {
                    double sk = k.x * tx + k.y * ty;
                    if (sk < smin) smin = sk;
                    if (sk > smax) smax = sk;
                }
            }
            smin -= s_pad; smax += s_pad;

            const double p0x = -d.c * d.a;
            const double p0y = -d.c * d.b;
            const double s0 = p0x * tx + p0y * ty;

            const double ax = p0x + (smin - s0) * tx;
            const double ay = p0y + (smin - s0) * ty;
            const double bx = p0x + (smax - s0) * tx;
            const double by = p0y + (smax - s0) * ty;

            cizgi_seg[di] = { worldToScreen(ax, ay), worldToScreen(bx, by) };
        }
        else {
            float xmin = -WIDTH / (2.f * M2PX), xmax = WIDTH / (2.f * M2PX);
            float y1 = 0.f, y2 = 0.f;
            if (std::abs(d.b) > 1e-12) {
                y1 = (float)((-d.a * xmin - d.c) / d.b);
                y2 = (float)((-d.a * xmax - d.c) / d.b);
            }
            else {
                float xfix = (float)(-d.c / d.a);
                xmin = xmax = xfix;
                y1 = -HEIGHT / (2.f * M2PX);
                y2 = HEIGHT / (2.f * M2PX);
            }
            cizgi_seg[di] = { worldToScreen(xmin, y1), worldToScreen(xmax, y2) };
        }
        };
    for (size_t i = 0; i < dogrular.size(); ++i) hazirla_cizgi(i);

    // — Şekiller —
    sf::CircleShape nokta(2.f); nokta.setOrigin(1.f, 1.f); nokta.setFillColor(sf::Color(180, 180, 180));

    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
        }

        window.clear(sf::Color(15, 15, 20));

        for (size_t i = 0; i < xs.size(); ++i) {
            nokta.setPosition(worldToScreen(xs[i], ys[i]));
            window.draw(nokta);
        }

        for (size_t i = 0; i < dogrular.size(); ++i) {
            sf::VertexArray line(sf::Lines, 2);
            line[0].position = cizgi_seg[i].p1;
            line[0].color = sf::Color::Cyan;
            line[1].position = cizgi_seg[i].p2;
            line[1].color = sf::Color::Cyan;
            window.draw(line);
        }

        {
            sf::CircleShape merkez(5.f);
            merkez.setOrigin(5.f, 5.f);
            merkez.setFillColor(sf::Color::Red);
            merkez.setPosition(worldToScreen(0, 0));
            window.draw(merkez);
        }

        for (const auto& k : secilen_koseler) {
            sf::CircleShape p(5.f);
            p.setOrigin(5.f, 5.f);
            p.setFillColor(sf::Color(230, 200, 40));
            p.setPosition(worldToScreen(k.x, k.y));
            window.draw(p);
        }

        if (en_skor >= 0.0) {
            sf::CircleShape kose(7.f);
            kose.setOrigin(7.f, 7.f);
            kose.setFillColor(sf::Color::Yellow);
            kose.setPosition(worldToScreen(en_x, en_y));
            window.draw(kose);

            auto ciz_kalin_cizgi = [&](sf::Vector2f p0, sf::Vector2f p1, float kalinlik, sf::Color col) {
                const float dx = p1.x - p0.x, dy = p1.y - p0.y;
                const float len = std::sqrt(dx * dx + dy * dy);
                if (len < 1e-3f) return;
                sf::RectangleShape rect(sf::Vector2f(len, kalinlik));
                rect.setOrigin(0.f, kalinlik * 0.5f);
                rect.setPosition(p0);
                rect.setRotation(std::atan2(dy, dx) * 180.f / 3.14159265f);
                rect.setFillColor(col);
                window.draw(rect);
                };
            ciz_kalin_cizgi(worldToScreen(0, 0), worldToScreen(en_x, en_y), 7.f, sf::Color::Magenta);

            if (!font.getInfo().family.empty()) {
                char buf[64];
                std::snprintf(buf, sizeof(buf), "r = %.2f m\naci = %.2f°", en_r, en_aci);
                sf::Text text(buf, font, 14);
                text.setFillColor(sf::Color::White);
                text.setPosition(worldToScreen(en_x, en_y) + sf::Vector2f(10.f, -20.f));
                window.draw(text);
            }
        }

        if (!screenshot_alindi) {
            sf::Texture texture; texture.create(WIDTH, HEIGHT);
            texture.update(window);
            sf::Image screenshot = texture.copyToImage();
            std::filesystem::create_directories("ciktilar");
            screenshot.saveToFile("ciktilar/gorsel.png");
            screenshot_alindi = true;
        }

        window.display();
    }

    return 0;
}
