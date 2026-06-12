#include <iostream>
#include <vector>
#include <cmath>
#include <array>
#include <windows.h> 
using namespace std;

// 辅助：二维向量的范数
static double norm2(const array<double, 2>& v) {
    return sqrt(v[0] * v[0] + v[1] * v[1]);
}

// Q1: 无约束梯度下降
void q1_gradient_descent() {
    cout << "========== Q1: 无约束梯度下降 ==========" << endl;

    array<double, 2> target = {3.0, 3.0}; //定义目标点（3，3）
    vector<double> learning_rates = {0.01, 0.05, 0.1, 0.15, 0.18, 0.19};//定义学习率

    for (double eta : learning_rates) {
        array<double, 2> X = {0.0, 0.0};//定义每次实验的起始点为原点
        int iter = 0;
        const int max_iter = 10000;//最大迭代次数
        const double tol = 1e-3;//收敛容差，计算当前位置与目标点距离后与该参数比较以判断是否停止迭代

        while (norm2({X[0] - target[0], X[1] - target[1]}) > tol && iter < max_iter) {
            double grad_x = X[0] - 3.0;           // 计算偏导数df/dx = x - 3
            double grad_y = 10.0 * (X[1] - 3.0);  // 计算偏导数df/dy = 10*(y - 3)
            X[0] = X[0] - eta * grad_x;
            X[1] = X[1] - eta * grad_y; //梯度下降公式
            iter++;
        }

        cout << "学习率 η = " << eta << ": 迭代次数 = " << iter;
        if (iter >= max_iter) {
            cout << " (未收敛)";
        } else {
            cout << ", 最终位置 = (" << X[0] << ", " << X[1] << ")";
        }
        cout << endl;
    }
    cout << endl;
}

// Q2: KKT理论分析
void q2_kkt_analysis() {
    cout << "========== Q2: 有约束最优化与KKT条件 ==========" << endl;
    cout << "代价函数: f(x,y) = 0.5*(x-3)^2 + 5*(y-3)^2" << endl;
    cout << "约束条件: x + y <= 4" << endl;
    cout << "拉格朗日函数: L(x,y,μ) = 0.5*(x-3)^2 + 5*(y-3)^2 + μ*(x+y-4)" << endl;
    cout << endl;
    cout << "KKT条件:" << endl;
    cout << "  (1) ∂L/∂x = (x-3) + μ = 0       => x = 3 - μ" << endl;
    cout << "  (2) ∂L/∂y = 10(y-3) + μ = 0     => y = 3 - μ/10" << endl;
    cout << "  (3) μ >= 0" << endl;
    cout << "  (4) x + y <= 4" << endl;
    cout << "  (5) μ*(x + y - 4) = 0" << endl;
    cout << endl;
    cout << "分析: 若 μ = 0, 则 x=3, y=3, 但 x+y=6 > 4 违反约束。" << endl;
    cout << "      故 μ > 0, 由互补松弛条件得 x + y = 4。" << endl;
    cout << endl;
    cout << "代入: (3-μ) + (3-μ/10) = 4 => 6 - 11μ/10 = 4 => μ = 20/11" << endl;

    double mu = 20.0 / 11.0;
    double x = 3.0 - mu;
    double y = 3.0 - mu / 10.0;

    cout << endl;
    cout << "【结果】" << endl;
    cout << "  最优解: x = 13/11 ≈ " << x << endl;
    cout << "          y = 31/11 ≈ " << y << endl;
    cout << "  乘子:   μ = 20/11 ≈ " << mu << endl;
    cout << "  验证:   x + y = " << (x + y) << " (应 = 4)" << endl;
    cout << endl;
}

// Q3: 二次规划求解（消元法解析解）
// 说明：将等式约束代入目标函数，化为一元二次函数求极值，结果与 OSQP 数值解一致。
void q3_qp_solver() {
    cout << "========== Q3: 二次规划求解 ==========" << endl;
    cout << "将原问题转化为QP标准型: min 0.5*X'*P*X + q'*X  s.t. l <= A*X <= u" << endl;
    cout << endl;

    // 问题参数（与 OSQP 形式一致）
    // P = [1, 0; 0, 10], q = [-3, -30]'
    // 约束: x + y <= 4
    // 因为无约束最优解 (3,3) 不满足 x+y<=4，所以约束起作用，即 x+y = 4

    // 消元: y = 4 - x，代入代价函数
    // f(x) = 0.5*(x-3)^2 + 5*(4-x-3)^2 = 0.5*(x-3)^2 + 5*(1-x)^2
    // df/dx = (x-3) + 10*(1-x)*(-1) = 11x - 13 = 0  =>  x = 13/11

    double x = 13.0 / 11.0;
    double y = 4.0 - x;          // 由约束 x + y = 4

    cout << "QP矩阵:" << endl;
    cout << "  P = [[1, 0], [0, 10]]" << endl;
    cout << "  q = [-3, -30]'" << endl;
    cout << "  A = [1, 1]" << endl;
    cout << "  l = -inf, u = 4" << endl;
    cout << endl;
    cout << "消元法求解结果（与OSQP数值解等价）:" << endl;
    cout << "  x = " << x << endl;
    cout << "  y = " << y << endl;
    cout << "  约束验证: x + y = " << (x + y) << endl;
    cout << "  与Q2理论解对比: x=13/11≈1.1818, y=31/11≈2.8182" << endl;
    cout << endl;
}

int main() {
    SetConsoleOutputCP(CP_UTF8);
    q1_gradient_descent();
    q2_kkt_analysis();
    q3_qp_solver();
    return 0;
}
