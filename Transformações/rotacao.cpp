#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>

#define  M_PI 3.141592653589793

struct Vec {
    double x, y, z;
    double w = 1.0; // Adicionado componente W para coordenadas homogêneas pertencentes a R^4

    Vec operator/(double d) const { return {x / d, y / d, z / d}; }
    Vec operator-(const Vec& v) const { return {x - v.x, y - v.y, z - v.z}; }
    
    friend std::ostream& operator<<(std::ostream& os, const Vec& v) {
        return os << "(" << v.x << ", " << v.y << ", " << v.z << ")";
    }
};

double dotProduct(const Vec& v1, const Vec& v2) {
    return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
}

Vec crossProduct(const Vec& a, const Vec& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vec normalize(const Vec& v) {
    double len = std::sqrt(dotProduct(v, v));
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

class RotacaoMatrix {
private:
    Mat4 matrizFinal; // A matriz combinada final (Ru)

public:
    RotacaoMatrix(Vec P, Vec u_in, double angulo) {
        Vec k_linha = normalize(u_in);
        Vec w_temp = (std::abs(k_linha.x) > 0.9) ? Vec{0,1,0} : Vec{1,0,0};
        Vec i_linha = normalize(crossProduct(k_linha, w_temp));
        Vec j_linha = crossProduct(k_linha, i_linha);

        Mat4 M_x_xlinha;
        
        // Linha 0 (Eixo i')
        M_x_xlinha.m[0][0] = i_linha.x; M_x_xlinha.m[0][1] = i_linha.y; M_x_xlinha.m[0][2] = i_linha.z; 
        M_x_xlinha.m[0][3] = -dotProduct(P, i_linha); // -P . i'
        
        // Linha 1 (Eixo j')
        M_x_xlinha.m[1][0] = j_linha.x; M_x_xlinha.m[1][1] = j_linha.y; M_x_xlinha.m[1][2] = j_linha.z; 
        M_x_xlinha.m[1][3] = -dotProduct(P, j_linha); // -P . j'
        
        // Linha 2 (Eixo k')
        M_x_xlinha.m[2][0] = k_linha.x; M_x_xlinha.m[2][1] = k_linha.y; M_x_xlinha.m[2][2] = k_linha.z; 
        M_x_xlinha.m[2][3] = -dotProduct(P, k_linha); // -P . k'

        // Construir R_z (Rotação no eixo Z)
        Mat4 R_z;
        double c = std::cos(angulo);
        double s = std::sin(angulo);
        
        R_z.m[0][0] = c;  R_z.m[0][1] = -s; 
        R_z.m[1][0] = s;  R_z.m[1][1] = c;

        Mat4 M_xlinha_x;
        
        // Coluna 0 (i')
        M_xlinha_x.m[0][0] = i_linha.x; M_xlinha_x.m[1][0] = i_linha.y; M_xlinha_x.m[2][0] = i_linha.z;
        // Coluna 1 (j')
        M_xlinha_x.m[0][1] = j_linha.x; M_xlinha_x.m[1][1] = j_linha.y; M_xlinha_x.m[2][1] = j_linha.z;
        // Coluna 2 (k')
        M_xlinha_x.m[0][2] = k_linha.x; M_xlinha_x.m[1][2] = k_linha.y; M_xlinha_x.m[2][2] = k_linha.z;
        // Coluna 3 (Posição P)
        M_xlinha_x.m[0][3] = P.x;       M_xlinha_x.m[1][3] = P.y;       M_xlinha_x.m[2][3] = P.z;

        matrizFinal = M_xlinha_x * (R_z * M_x_xlinha);
        
        // Mostrar as matrizes geradas
        // M_x_xlinha.print("M_xx' (Mundo -> Local)");
        // R_z.print("R_z (Rotacao no Z)");
        // M_xlinha_x.print("M_x'x (Local -> Mundo)");
        // matrizFinal.print("Ru (Matriz Final Combinada)");
    }

    Vec aplicar(Vec v) {
        return matrizFinal * v;
    }
};

int main() {
    // Configuração: Rotacionar ponto (2,0,0) em torno de um eixo Y localizado em (1,0,0)
    // Isso deve levar o ponto para (0,0,0) após 180 graus (PI).
    
    Vec pivo = {1.0, 0.0, 0.0};
    Vec eixo = {0.0, 1.0, 0.0}; 
    double angulo = M_PI; // 180 graus

    std::cout << "Configurando Rotacao...\n";
    RotacaoMatrix rot(pivo, eixo, angulo);

    Vec ponto = {2.0, 0.0, 0.0};
    Vec resultado = rot.aplicar(ponto);

    std::cout << "Resultado Final: " << resultado << "\n";

    return 0;
}