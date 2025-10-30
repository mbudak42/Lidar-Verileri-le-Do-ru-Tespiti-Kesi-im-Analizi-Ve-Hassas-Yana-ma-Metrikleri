#include <SFML/Graphics.hpp>
#include <SFML/Config.hpp>
#include <iostream>
#include <string>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <filesystem>

#include "analiz.hpp"

// --- Sürümü derleme çıktısında görmek için ---
#define STR2(x) #x
#define STR(x) STR2(x)
#pragma message ("[SFML] Version detected: " STR(SFML_VERSION_MAJOR) "." STR(SFML_VERSION_MINOR) "." STR(SFML_VERSION_PATCH))
// --------------------------------------------

constexpr float M2PX = 80.f;
constexpr int WIDTH = 1000;
constexpr int HEIGHT = 800;

static inline sf::Vector2f worldToScreen(double x, double y) {
    return { WIDTH / 2.f + static_cast<float>(x * M2PX),
             HEIGHT / 2.f - static_cast<float>(y * M2PX) };
}

int main(int argc, char** argv) {
    // Basit yardım
    if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
        std::cout <<
            "Kullanim:\n"
            "  app [toml_yolu] [--toml F] [--eps E] [--min-inlier N]\n"
            "      [--angle-min-deg D] [--max-r R] [--seed S]\n"
            "Ornek:\n"
            "  app data/Ornek.toml --eps 0.03 --min-inlier 8 --angle-min-deg 60 --max-r 5\n";
        return 0;
    }

    std::string dosya_yolu = "data/Ornek.toml";
    parse_args(argc, argv, dosya_yolu,
        RANSAC_EPS, MIN_INLIER_SAYI,
        KOSE_ACI_ALT_DEG, MAX_KESISIM_YARICAP, RNG_SEED);

    LidarToml veri;
    if (!toml_oku(dosya_yolu, veri)) {
        std::cerr << "[HATA] TOML dosyasi okunamadi!\n";
        return 1;
    }

    std::vector<double> xs, ys;
    std::vector<size_t> orijinal_indeksler;
    size_t gecersiz_sayisi = 0;
    filtrele_ve_donustur(veri.tarama, xs, ys, orijinal_indeksler, gecersiz_sayisi);

    std::cout << "[Durum] menzil_toplam=" << veri.tarama.menziller.size()
        << ", gecerli=" << xs.size()
        << ", gecersiz=" << gecersiz_sayisi << "\n";

    if (xs.size() < MIN_INLIER_SAYI) {
        std::cout << "[Uyari] Gecerli nokta sayisi yetersiz.\n";
        return 0;
    }

    auto dogrular = dogrulari_bul_ransac(xs, ys, RANSAC_EPS, RANSAC_ITER, MIN_INLIER_SAYI);
    std::cout << "[RANSAC] bulunan_dogru_sayisi=" << dogrular.size() << "\n";

    // --- Kose arama ---
    struct Kose { double x, y, aci_deg, r; size_t i, j; double skor; };
    std::vector<Kose> secilen_koseler;

    size_t kose_say = 0;
    double en_skor = -1.0;
    double en_x = 0.0, en_y = 0.0, en_aci = 0.0, en_r = 0.0;
    size_t en_i = (size_t)-1, en_j = (size_t)-1;

    for (size_t i = 0; i < dogrular.size(); ++i) {
        for (size_t j = i + 1; j < dogrular.size(); ++j) {
            double aci_deg = dogrular_arasi_aci_rad(dogrular[i], dogrular[j]) * 180.0 / PI;
            if (aci_deg < KOSE_ACI_ALT_DEG) continue;

            double xk, yk;
            if (!kesisim_noktasi(dogrular[i], dogrular[j], xk, yk)) continue;

            double r = std::hypot(xk, yk);
            if (r > MAX_KESISIM_YARICAP) continue;

            double skor = static_cast<double>(dogrular[i].ic_noktalar.size()) *
                static_cast<double>(dogrular[j].ic_noktalar.size());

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

    // Çıktı klasörü
    std::filesystem::create_directories("ciktilar");

    // Özet CSV
    {
        std::ofstream csv("ciktilar/ozet.csv");
        csv << "menzil_toplam,gecerli,gecersiz,bulunan_dogru_sayisi,kose_sayisi";
        if (en_skor >= 0.0) csv << ",en_x,en_y,en_aci_deg,en_r,en_skor";
        csv << "\n";

        csv << veri.tarama.menziller.size() << ','
            << xs.size() << ','
            << gecersiz_sayisi << ','
            << dogrular.size() << ','
            << secilen_koseler.size();

        if (en_skor >= 0.0)
            csv << ',' << std::fixed << std::setprecision(6)
            << en_x << ',' << en_y << ','
            << en_aci << ',' << en_r << ','
            << en_skor;
        csv << '\n';
    }

    // Köşe listesi CSV
    {
        std::ofstream csv("ciktilar/koseler.csv");
        csv << "i,j,x,y,aci_deg,r,skor\n";
        csv << std::fixed << std::setprecision(6);
        for (auto& k : secilen_koseler) {
            csv << k.i << ',' << k.j << ','
                << k.x << ',' << k.y << ','
                << k.aci_deg << ',' << k.r << ','
                << k.skor << '\n';
        }
    }

    // === SFML 2.6.x ===
    sf::RenderWindow window(sf::VideoMode(WIDTH, HEIGHT), "LIDAR - RANSAC Gorsellestirme");
    window.setFramerateLimit(60);

    sf::Font font;
    // Önce proje içi bir font dene; olmazsa sistem yolu
    if (!font.loadFromFile("assets/arial.ttf")) {
        if (!font.loadFromFile("C:/Windows/Fonts/arial.ttf"))
            std::cerr << "[Uyari] Font yuklenemedi.\n";
    }

    bool screenshot_alindi = false;

    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed)
                window.close();
        }

        window.clear(sf::Color(15, 15, 20));

        // Noktalar
        for (size_t i = 0; i < xs.size(); ++i) {
            sf::CircleShape nokta(2.f);
            nokta.setOrigin({ 1.f, 1.f });
            nokta.setFillColor(sf::Color(180, 180, 180));
            nokta.setPosition(worldToScreen(xs[i], ys[i]));
            window.draw(nokta);
        }

        // Doğrular 
        for (const auto& d : dogrular) {
            float xmin = -WIDTH / (2.f * M2PX);
            float xmax = WIDTH / (2.f * M2PX);
            float y1 = 0.f, y2 = 0.f;

            if (std::abs(d.b) > 1e-12) {
                y1 = static_cast<float>((-d.a * xmin - d.c) / d.b);
                y2 = static_cast<float>((-d.a * xmax - d.c) / d.b);
            }
            else {
                // dik doğrular: x sabit, tüm yükseklik boyunca çiz
                float xfix = static_cast<float>(-d.c / d.a);
                xmin = xmax = xfix;
                y1 = -HEIGHT / (2.f * M2PX);
                y2 = HEIGHT / (2.f * M2PX);
            }

            sf::VertexArray line(sf::Lines, 2);
            line[0].position = worldToScreen(xmin, y1);
            line[0].color = sf::Color::Cyan;
            line[1].position = worldToScreen(xmax, y2);
            line[1].color = sf::Color::Cyan;
            window.draw(line);
        }

        // Merkez
        {
            sf::CircleShape merkez(5.f);
            merkez.setOrigin({ 5.f, 5.f });
            merkez.setFillColor(sf::Color::Red);
            merkez.setPosition(worldToScreen(0, 0));
            window.draw(merkez);
        }

        // Tüm seçilen köşeler (küçük marker)
        for (const auto& k : secilen_koseler) {
            sf::CircleShape p(4.f);
            p.setOrigin({ 4.f, 4.f });
            p.setFillColor(sf::Color(230, 200, 40)); // sarımsı
            p.setPosition(worldToScreen(k.x, k.y));
            window.draw(p);
        }

        // En iyi köşe
        if (en_skor >= 0.0) {
            sf::CircleShape kose(6.f);
            kose.setOrigin({ 6.f, 6.f });
            kose.setFillColor(sf::Color::Yellow);
            kose.setPosition(worldToScreen(en_x, en_y));
            window.draw(kose);

            sf::VertexArray mesafe(sf::Lines, 2);
            mesafe[0].position = worldToScreen(0, 0);
            mesafe[0].color = sf::Color::White;
            mesafe[1].position = worldToScreen(en_x, en_y);
            mesafe[1].color = sf::Color::White;
            window.draw(mesafe);

            if (!font.getInfo().family.empty()) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2)
                    << "r = " << en_r << " m\n"
                    << "aci = " << en_aci << "°";
                sf::Text text(oss.str(), font, 14);
                text.setFillColor(sf::Color::White);
                text.setPosition(worldToScreen(en_x, en_y) + sf::Vector2f(10.f, -20.f));
                window.draw(text);
            }
        }

        // İlk karede ekran görüntüsü
        if (!screenshot_alindi) {
            sf::Texture texture;
            texture.create(WIDTH, HEIGHT);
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
