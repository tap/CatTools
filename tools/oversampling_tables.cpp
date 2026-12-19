//
// Copyright 2026 Timothy Place

/// @file
/// Writes `include/cattools/support/oversampling_tables.h`: the oversamplers' low-passes, which
/// no setting changes, as constants. Each is catenae's Butterworth `from_spec()` at its frequency, in
/// `float` and `double`, its rows printed exactly, so the constant is the design bit for bit and a
/// configuration need not hold it. CTest's `tools.OversamplingTablesAreTheGeneratorsOutput` fails
/// when the committed header is not what this writes.
///
///     cattools_oversampling_tables include/cattools/support/oversampling_tables.h

#include <algorithm>
#include <cinttypes>
#include <cstddef>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "catenae/biquad_design.h"

namespace {

    template <typename S>
    const char* type_name() noexcept {
        return sizeof(S) == sizeof(float) ? "float" : "double";
    }


    // `value` exactly as a hexadecimal literal, its digits trimmed, the same on every host (a C
    // library's %a pads them on some), with `f` for float.
    template <typename S>
    std::string text(S value) {
        const char* const suffix = sizeof(S) == sizeof(float) ? "f" : "";
        double            v      = static_cast<double>(value);
        if (std::fpclassify(v) == FP_ZERO) {
            return std::string(std::signbit(v) ? "-0x0p+0" : "0x0p+0") + suffix;
        }
        std::string out = v < 0.0 ? "-0x1" : "0x1";
        int         e   = 0;
        double      f   = std::frexp(std::fabs(v), &e) * 2.0 - 1.0; // [0, 1): the fraction past 1
        if (f > 0.0) {
            out += '.';
            while (f > 0.0) {
                f *= 16.0;
                const int digit = static_cast<int>(f);
                out += "0123456789abcdef"[digit];
                f -= digit;
            }
        }
        char exponent[16];
        std::snprintf(exponent, sizeof(exponent), "p%+d", e - 1);
        return out + exponent + suffix;
    }


    // Lines of `value, // comment` at `indent`, their comments aligned as clang-format aligns them.
    void block(std::FILE* out, const char* indent, const std::vector<std::pair<std::string, const char*>>& lines) {
        std::size_t width = 0;
        for (const auto& line : lines) {
            width = std::max(width, line.first.size() + 1);
        }
        for (const auto& line : lines) {
            std::fprintf(out, "%s%-*s // %s\n", indent, static_cast<int>(width), (line.first + ",").c_str(),
                         line.second);
        }
    }


    // One low-pass of order `Order` at `frequency` cycles per frame: its rows and its numbers.
    template <typename S, std::size_t Order>
    bool write_design(std::FILE* out, const char* name, double frequency, bool first = false) {
        const auto design = catenae::butterworth_design<S, Order>::from_spec({frequency});
        if (!design) {
            return false;
        }
        constexpr std::size_t sections = Order / 2;
        std::fprintf(out, "%s        /// Order %zu at %g of the higher rate.\n", first ? "" : "\n", Order, frequency);
        std::fprintf(out, "        static constexpr std::array<std::array<%s, 5>, %zu> k_%s_rows = {{\n",
                     type_name<S>(), sections, name);
        static const char* const coefficient[] = {"b0", "b1", "b2", "a1", "a2"};
        for (const auto& row : design->table()) {
            std::fprintf(out, "            {{\n");
            std::vector<std::pair<std::string, const char*>> lines;
            for (std::size_t i = 0; i < row.size(); ++i) {
                lines.emplace_back(text<S>(row[i]), coefficient[i]);
            }
            block(out, "                ", lines);
            std::fprintf(out, "            }},\n");
        }
        std::fprintf(out, "        }};\n");
        const catenae::biquad_numbers& n = design->numbers();
        std::fprintf(out, "\n        /// Its numbers, as `from_spec()` reports them.\n");
        std::fprintf(out, "        static constexpr catenae::biquad_numbers k_%s_numbers = {\n", name);
        block(out, "            ",
              {{text<float>(n.nominal_latency), "nominal latency"},
               {text<float>(n.latency_deviation), "its deviation"},
               {std::to_string(n.tail_frames), "the exact tail"},
               {std::to_string(n.practical_tail_frames), "the practical tail"},
               {text<float>(n.flush_residue), "the flush's residue"}});
        std::fprintf(out, "        };\n");
        return true;
    }


    template <typename S>
    bool write_format(std::FILE* out) noexcept {
        std::fprintf(out, "\n\n    /// The low-passes in %s.\n", type_name<S>());
        std::fprintf(out, "    template <>\n    struct oversampling_tables<%s> {\n", type_name<S>());
        // `oversampling`: order 4 at 0.45 of the original Nyquist at the higher rate.
        const bool made = write_design<S, 4>(out, "by2", 0.45 / 2.0, true) && write_design<S, 4>(out, "by4", 0.45 / 4.0)
                          && write_design<S, 4>(out, "by8", 0.45 / 8.0)
                          // `cascade_oversampling`: order 8 at 0.225, every doubling's.
                          && write_design<S, 8>(out, "doubling", 0.225);
        std::fprintf(out, "    };\n");
        return made;
    }

} // namespace


int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: %s oversampling_tables.h\n", argv[0]);
        return 2;
    }
    std::FILE* out = std::fopen(argv[1], "wb");
    if (out == nullptr) {
        return 1;
    }
    std::fprintf(out, "//\n// Copyright 2026 Timothy Place\n\n");
    std::fprintf(out, "/// @file\n");
    std::fprintf(out, "/// @brief The oversamplers' low-passes as constants, written by "
                      "`tools/oversampling_tables.cpp`.\n");
    std::fprintf(out, "///\n/// Generated: do not edit. Each is catenae's Butterworth `from_spec()` at its frequency, "
                      "its rows\n/// printed exactly.\n\n");
    std::fprintf(out,
                 "#ifndef CATTOOLS_SUPPORT_OVERSAMPLING_TABLES_H\n#define CATTOOLS_SUPPORT_OVERSAMPLING_TABLES_H\n\n");
    std::fprintf(out,
                 "#include <array>\n\n#include \"catenae/biquad_design.h\"\n#include \"cattools/namespace.h\"\n\n");
    std::fprintf(out, "CATTOOLS_BEGIN_NAMESPACE\n\n\nnamespace detail {\n\n");
    std::fprintf(out,
                 "    /// The tables of one format.\n    template <typename S>\n    struct oversampling_tables;\n");
    const bool made = write_format<float>(out) && write_format<double>(out);
    std::fprintf(out, "\n} // namespace detail\n\n\nCATTOOLS_END_NAMESPACE\n\n");
    std::fprintf(out, "#endif // CATTOOLS_SUPPORT_OVERSAMPLING_TABLES_H\n");
    std::fclose(out);
    return made ? 0 : 1;
}
