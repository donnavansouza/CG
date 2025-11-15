#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm> 

struct Vec {
    double x, y, z;

    Vec operator/(double d) const { return {x / d, y / d, z / d}; }
    Vec operator*(double d) const { return {x * d, y * d, z * d}; }
    Vec operator+(const Vec& v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vec operator-(const Vec& v) const { return {x - v.x, y - v.y, z - v.z}; }
};

double dotProduct(const Vec& v1, const Vec& v2) {
    return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
}

Vec crossProduct(const Vec& a, const Vec& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

double calculaNorma(const Vec& vec) {
    return std::sqrt(dotProduct(vec, vec));
}

Vec normalize(const Vec& v) {
    double len = calculaNorma(v);
    if (len == 0.0) return {0.0, 0.0, 0.0};
    return v / len;
}

class Ray {
public:
    Vec P0; // Ponto de origem
    Vec d;  // Vetor direção (normalizado)

    Ray(const Vec& origin, const Vec& direction) : P0(origin), d(normalize(direction)) {}
};

class Cilindro {
public:
    Vec ct, cb; // Centro do topo (ct) e centro da base (cb)
    double R;  // Raio
    Vec dc;    // Vetor direção (eixo) normalizado, da base para o topo
    double H;  // Altura

    Cilindro(Vec ct_in, Vec cb_in, double R_in) : ct(ct_in), cb(cb_in), R(R_in) {
        dc = normalize(ct - cb);
        H = calculaNorma(ct - cb);
    }
};

const double EPS = 1e-6;

bool intersecaoRayCilindro(const Ray& ray, double& t_int, Vec& normal, const Cilindro& cilindro) {

    // Pega os atributos do raio
    Vec P0 = ray.P0;
    Vec d = ray.d;

    //Pega os atributos do cilindro
    Vec cb = cilindro.cb;
    Vec dc = cilindro.dc;
    double radius = cilindro.R;
    double height = cilindro.H;

    Vec PminusB = P0 - cb;

    Vec w = d - dc * dotProduct(d, dc);
    Vec v = PminusB - dc * dotProduct(PminusB, dc);

    double a = dotProduct(w, w);
    double b = 2.0 * dotProduct(w, v);
    double c = dotProduct(v, v) - radius * radius;

    std::vector<double> candidates;

    // Interseção com a superfície
    if (std::fabs(a) > EPS) {
        double delta = b * b - 4 * a * c;
        if (delta >= 0) { // delta = 0 (tangente)
            double sqrtDelta = std::sqrt(delta);
            double t0 = (-b - sqrtDelta) / (2 * a);
            double t1 = (-b + sqrtDelta) / (2 * a);

            for (double t : {t0, t1}) {
                if (t > EPS) {
                    Vec P = P0 + d * t;
                    double h = dotProduct(P - cb, dc);
                    // Verifica se o ponto está entre a base e o topo, se a intersecção é válida
                    if (h >= -EPS && h <= height + EPS) {
                        candidates.push_back(t);
                    }
                }
            }
        }
    }

    // Interseção com a base inferior (plano)
    double denom = dotProduct(d, dc);
    if (std::fabs(denom) > EPS) {
        double t_base = dotProduct(cb - P0, dc) / denom;
        if (t_base > EPS) {
            Vec P = P0 + d * t_base;
            Vec diff = P - cb;
            // Verifica se o ponto está dentro do círculo da base
            double dist_squared = dotProduct(diff, diff);
            if (dist_squared <= (radius * radius) + EPS) {
                candidates.push_back(t_base);
            }
        }

        // Interseção com a base superior (plano)
        Vec topCenter = cb + dc * height; // ou cilindro.ct
        double t_top = dotProduct(topCenter - P0, dc) / denom;
        if (t_top > EPS) {
            Vec P = P0 + d * t_top;
            Vec diff = P - topCenter;
            // Verifica se o ponto está dentro do círculo do topo
            double dist_squared = dotProduct(diff, diff);
            if (dist_squared <= (radius * radius) + EPS) {
                candidates.push_back(t_top);
            }
        }
    }

    // Encontra a interseção mais próxima
    if (candidates.empty()) return false;

    double t_min = *std::min_element(candidates.begin(), candidates.end());

    t_int = t_min;
    Vec P = P0 + d * t_int;

    // Calcula normal
    double h = dotProduct(P - cb, dc);
    if (h < EPS) {
        normal = dc * -1.0; // Normal da base inferior
    } else if (h > height - EPS) {
        normal = dc; // Normal da base superior
    } else {
        // Normal da superfície lateral
        Vec proj = cb + dc * h; // Ponto no eixo mais próximo de P
        normal = normalize(P - proj);
    }

    return true;
}