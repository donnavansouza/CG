#include <iostream>
#include <iomanip>
#include <cmath>

struct Vec {
    double x, y, z;
    double w = 1.0; // Coordenada homogênea

    friend std::ostream& operator<<(std::ostream& os, const Vec& v) {
        return os << "(" << v.x << ", " << v.y << ", " << v.z << ")";
    }
};

struct Mat4 {
    double m[4][4];

    Mat4() {
        for(int i=0; i<4; i++)
            for(int j=0; j<4; j++)
                m[i][j] = (i == j) ? 1.0 : 0.0;
    }

    // Multiplicação Matriz x Vetor
    Vec operator*(const Vec& v) const {
        double x = m[0][0]*v.x + m[0][1]*v.y + m[0][2]*v.z + m[0][3]*v.w;
        double y = m[1][0]*v.x + m[1][1]*v.y + m[1][2]*v.z + m[1][3]*v.w;
        double z = m[2][0]*v.x + m[2][1]*v.y + m[2][2]*v.z + m[2][3]*v.w;
        return {x, y, z};
    }
    
    // Multiplicação Matriz x Matriz 
    Mat4 operator*(const Mat4& other) const {
        Mat4 res;
        for(int i=0; i<4; i++) {
            for(int j=0; j<4; j++) {
                res.m[i][j] = 0;
                for(int k=0; k<4; k++)
                    res.m[i][j] += m[i][k] * other.m[k][j];
            }
        }
        return res;
    }

    void print(const std::string& nome) {
        std::cout << "--- " << nome << " ---\n";
        for(int i=0; i<4; i++) {
            std::cout << "| ";
            for(int j=0; j<4; j++)
                std::cout << std::setw(5) << m[i][j] << " ";
            std::cout << "|\n";
        }
        std::cout << "\n";
    }
};



class Escala {
public:
    Mat4 mat;

    // Recebe os fatores de escala (sx, sy, sz)
    Escala(double sx, double sy, double sz) {
        // Alteramos apenas a diagonal principal.
        mat.m[0][0] = sx;
        mat.m[1][1] = sy;
        mat.m[2][2] = sz;
        
        // Visualmente:
        // [ sx 0  0  0 ]
        // [ 0  sy 0  0 ]
        // [ 0  0  sz 0 ]
        // [ 0  0  0  1 ]
    }

    Vec aplicar(const Vec& v) {
        return mat * v;
    }
};


int main() {
    Vec ponto = {1.0, 1.0, 1.0};
    std::cout << "Ponto Original: " << ponto << "\n\n";

    // Vamos dobrar o tamanho em X e Y, manter Z igual
    Escala S(2.0, 2.0, 1.0);
    S.mat.print("Matriz de Escala (S)");
    
    Vec pontoEscalado = S.aplicar(ponto);
    std::cout << "Apos Escala: " << pontoEscalado << "\n\n";

    return 0;
}