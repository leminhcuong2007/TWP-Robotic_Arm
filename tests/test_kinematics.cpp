#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "puma/kinematics.hpp"
#include "puma/types.hpp"

#ifndef PUMA_REF_CSV
#define PUMA_REF_CSV "tests/data/reference_fk.csv"
#endif

int main() {
    std::ifstream in(PUMA_REF_CSV);
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", PUMA_REF_CSV);
        return 2;
    }

    const double tol = 1e-9;
    double max_err = 0.0;
    std::size_t rows = 0, failures = 0;

    std::string line;
    std::getline(in, line);  // skip header

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        ++rows;

        std::vector<double> v;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));

        if (v.size() != 22) {
            std::fprintf(stderr, "row %zu: expected 22 columns, got %zu\n", rows, v.size());
            ++failures;
            continue;
        }

        puma::JointVector q;
        for (int i = 0; i < 6; ++i) q(i) = v[i];

        const puma::Transform T = puma::forward(q);

        double row_err = 0.0;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                row_err = std::max(row_err, std::fabs(T(r, c) - v[6 + 4 * r + c]));

        max_err = std::max(max_err, row_err);
        if (row_err > tol) {
            if (failures < 5)
                std::fprintf(stderr, "row %zu: max error %.3e\n", rows, row_err);
            ++failures;
        }
    }

    std::printf("rows checked: %zu\n", rows);
    std::printf("max error:    %.3e (tolerance %.0e)\n", max_err, tol);
    std::printf("failures:     %zu\n", failures);

    return (rows > 0 && failures == 0) ? 0 : 1;
}