#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>

struct Vec {
    double x, y, z;
    double w = 1.0; // Adicionado componente W para coordenadas homogêneas pertencentes a R^4

    Vec operator+(const Vec& v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vec operator-(const Vec& v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vec operator/(double d) const { return {x / d, y / d, z / d}; }
    
    friend std::ostream& operator<<(std::ostream& os, const Vec& v) {
        return os << "(" << v.x << ", " << v.y << ", " << v.z << ")";
    }
};

double dotProduct(const Vec& v1, const Vec& v2) {
    return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
}

double norma(const Vec& v) {
    return std::sqrt(dotProduct(v, v));
}

Vec normalize(const Vec& v) {
    double len = norma(v);
    if (len == 0) return {0,0,0};
    return v / len;
}

struct Mat4 {
    double m[4][4];

    Mat4() { 
        for(int i=0; i<4; i++)
            for(int j=0; j<4; j++)
                m[i][j] = (i == j) ? 1.0 : 0.0;
    }

    // Multiplicação Matriz x Matriz
    Mat4 operator*(const Mat4& other) const {
        Mat4 res;
        for(int i=0; i<4; i++) {
            for(int j=0; j<4; j++) {
                res.m[i][j] = 0;
                for(int k=0; k<4; k++) {
                    res.m[i][j] += m[i][k] * other.m[k][j];
                }
            }
        }
        return res;
    }

    // Multiplicação Matriz x Vetor
    Vec operator*(const Vec& v) const {
        double x = m[0][0]*v.x + m[0][1]*v.y + m[0][2]*v.z + m[0][3]*v.w;
        double y = m[1][0]*v.x + m[1][1]*v.y + m[1][2]*v.z + m[1][3]*v.w;
        double z = m[2][0]*v.x + m[2][1]*v.y + m[2][2]*v.z + m[2][3]*v.w;
        // Ignorando o novo W para simplificar
        return {x, y, z};
    }

    // imprimi a matriz
    void print(const std::string& nome) {
        std::cout << "--- " << nome << " ---\n";
        for(int i=0; i<4; i++) {
            std::cout << "| ";
            for(int j=0; j<4; j++) {
                std::cout << std::fixed << std::setprecision(2) << std::setw(6) << m[i][j] << " ";
            }
            std::cout << "|\n";
        }
        std::cout << "\n";
    }
};

class ReflexaoPlano {
private:
    Mat4 matrizReflexao; // E_pi

public:
    ReflexaoPlano(Vec P, Vec n_in) { //ponto do plano e vetor orientação do plano
        Vec n = normalize(n_in);

        // Criar Matriz de Translação para a Origem (T_pi_0)
        // Translada por -P
        Mat4 T_pi_0;
        T_pi_0.m[0][3] = -P.x;
        T_pi_0.m[1][3] = -P.y;
        T_pi_0.m[2][3] = -P.z;

        // Criar Matriz de Householder (H = I - 2nn^T)
        // Essa matriz reflete vetores em relação a um plano que passa pela ORIGEM com normal n.
        Mat4 H;
        // Fórmula: H_ij = delta_ij - 2 * n_i * n_j
        // Coluna 0
        H.m[0][0] = 1.0 - 2.0 * n.x * n.x; 
        H.m[1][0] =     - 2.0 * n.y * n.x; 
        H.m[2][0] =     - 2.0 * n.z * n.x;
        
        // Coluna 1
        H.m[0][1] =     - 2.0 * n.x * n.y;
        H.m[1][1] = 1.0 - 2.0 * n.y * n.y;
        H.m[2][1] =     - 2.0 * n.z * n.y;

        // Coluna 2
        H.m[0][2] =     - 2.0 * n.x * n.z;
        H.m[1][2] =     - 2.0 * n.y * n.z;
        H.m[2][2] = 1.0 - 2.0 * n.z * n.z;

        // Criar Matriz de Translação de volta (T_0_pi)
        // Translada por +P
        Mat4 T_0_pi;
        T_0_pi.m[0][3] = P.x;
        T_0_pi.m[1][3] = P.y;
        T_0_pi.m[2][3] = P.z;

        // Multiplicar na ordem correta: E_pi = T_0_pi * H * T_pi_0
        matrizReflexao = T_0_pi * (H * T_pi_0);

        // Debug 
        // T_pi_0.print("T_pi_0 (Translada P p/ Origem)");
        // H.print("H (Householder na Origem)");
        // T_0_pi.print("T_0_pi (Translada de volta)");
        // matrizReflexao.print("E_pi (Matriz Final de Reflexao)");
    }

    Vec aplicar(Vec v) {
        return matrizReflexao * v;
    }
};

int main() {
    Vec P = {3.0, 4.0, 1.0};
    
    double inv_sqrt3 = 1.0 / std::sqrt(3.0);
    Vec n = {inv_sqrt3, inv_sqrt3, inv_sqrt3};

    std::cout << "--- Configurando Reflexao ---\n";
    std::cout << "Ponto no Plano P: " << P << "\n";
    std::cout << "Normal n: " << n << "\n\n";

    ReflexaoPlano reflexao(P, n);

    // --- Teste ---
    // Vamos testar com a origem (0,0,0).
    // Se o plano passa lá em cima em (3,4,1) com essa normal inclinada, 
    // a origem deve ser jogada para o "outro lado" do plano.
    Vec pontoTeste = {0.0, 0.0, 0.0};
    Vec resultado = reflexao.aplicar(pontoTeste);

    std::cout << "Reflexao do ponto " << pontoTeste << " resultou em: " << resultado << "\n";
    
    // --- Verificação Geométrica Simples ---
    // O ponto P (que pertence ao plano) NÃO deve se mover.
    Vec resultadoP = reflexao.aplicar(P);
    std::cout << "Reflexao do proprio ponto P " << P << " resultou em: " << resultadoP << " (Deve ser igual a P)\n";

    return 0;
}