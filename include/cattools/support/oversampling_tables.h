//
// Copyright 2026 Timothy Place

/// @file
/// @brief The oversamplers' low-passes as constants, written by `tools/oversampling_tables.cpp`.
///
/// Generated: do not edit. Each is catenae's Butterworth `from_spec()` at its frequency, its rows
/// printed exactly.

#ifndef CATTOOLS_SUPPORT_OVERSAMPLING_TABLES_H
#define CATTOOLS_SUPPORT_OVERSAMPLING_TABLES_H

#include <array>

#include "catenae/biquad_design.h"
#include "cattools/namespace.h"

CATTOOLS_BEGIN_NAMESPACE


namespace detail {

    /// The tables of one format.
    template <typename S>
    struct oversampling_tables;


    /// The low-passes in float.
    template <>
    struct oversampling_tables<float> {
        /// Order 4 at 0.225 of the higher rate.
        static constexpr std::array<std::array<float, 5>, 2> k_by2_rows = {{
            {{
                0x1.c3aa2cp-3f,  // b0
                0x1.c3aa2cp-2f,  // b1
                0x1.c3aa2cp-3f,  // b2
                -0x1.4f08e2p-3f, // a1
                0x1.76c65ap-5f,  // a2
            }},
            {{
                0x1.396f88p-2f,  // b0
                0x1.396f88p-1f,  // b1
                0x1.396f88p-2f,  // b2
                -0x1.d0ffbep-3f, // a1
                0x1.ce3dfcp-2f,  // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_by2_numbers = {
            0x1.87a03cp+0f, // nominal latency
            0x1.1bcf94p+1f, // its deviation
            449,            // the exact tail
            41,             // the practical tail
            0x1p-118f,      // the flush's residue
        };

        /// Order 4 at 0.1125 of the higher rate.
        static constexpr std::array<std::array<float, 5>, 2> k_by4_rows = {{
            {{
                0x1.32ad98p-4f, // b0
                0x1.32ad98p-3f, // b1
                0x1.32ad98p-4f, // b2
                -0x1.e6a8p-1f,  // a1
                0x1.fffb2ep-3f, // a2
            }},
            {{
                0x1.89031ap-4f,  // b0
                0x1.89031ap-3f,  // b1
                0x1.89031ap-4f,  // b2
                -0x1.37d408p+0f, // a1
                0x1.34299cp-1f,  // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_by4_numbers = {
            0x1.c552f2p+1f, // nominal latency
            0x1.2bbfe4p+1f, // its deviation
            701,            // the exact tail
            63,             // the practical tail
            0x1p-118f,      // the flush's residue
        };

        /// Order 4 at 0.05625 of the higher rate.
        static constexpr std::array<std::array<float, 5>, 2> k_by8_rows = {{
            {{
                0x1.7fa7bp-6f,   // b0
                0x1.7fa7bp-5f,   // b1
                0x1.7fa7bp-6f,   // b2
                -0x1.6bf7c2p+0f, // a1
                0x1.07e47ap-1f,  // a2
            }},
            {{
                0x1.bf1d62p-6f,  // b0
                0x1.bf1d62p-5f,  // b1
                0x1.bf1d62p-6f,  // b2
                -0x1.a82bcep+0f, // a1
                0x1.883b48p-1f,  // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_by8_numbers = {
            0x1.d441b4p+2f, // nominal latency
            0x1.f40d74p+1f, // its deviation
            1339,           // the exact tail
            122,            // the practical tail
            0x1p-118f,      // the flush's residue
        };

        /// Order 8 at 0.225 of the higher rate.
        static constexpr std::array<std::array<float, 5>, 4> k_doubling_rows = {{
            {{
                0x1.b6c524p-3f, // b0
                0x1.b6c524p-2f, // b1
                0x1.b6c524p-3f, // b2
                -0x1.45784p-3f, // a1
                0x1.04666cp-6f, // a2
            }},
            {{
                0x1.da4cdap-3f,  // b0
                0x1.da4cdap-2f,  // b1
                0x1.da4cdap-3f,  // b2
                -0x1.5fd33ep-3f, // a1
                0x1.920d4ep-4f,  // a2
            }},
            {{
                0x1.16e09p-2f,   // b0
                0x1.16e09p-1f,   // b1
                0x1.16e09p-2f,   // b2
                -0x1.9dbac8p-3f, // a1
                0x1.2a5fa4p-2f,  // a2
            }},
            {{
                0x1.6a20b2p-2f, // b0
                0x1.6a20b2p-1f, // b1
                0x1.6a20b2p-2f, // b2
                -0x1.0c9e4p-2f, // a1
                0x1.5a9086p-1f, // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_doubling_numbers = {
            0x1.8019d6p+1f, // nominal latency
            0x1.90f86ap+2f, // its deviation
            918,            // the exact tail
            86,             // the practical tail
            0x1p-118f,      // the flush's residue
        };
    };


    /// The low-passes in double.
    template <>
    struct oversampling_tables<double> {
        /// Order 4 at 0.225 of the higher rate.
        static constexpr std::array<std::array<double, 5>, 2> k_by2_rows = {{
            {{
                0x1.c3aa2ceae614ep-3,  // b0
                0x1.c3aa2ceae614ep-2,  // b1
                0x1.c3aa2ceae614ep-3,  // b2
                -0x1.4f08e2a2faf0ep-3, // a1
                0x1.76c6593a4d119p-5,  // a2
            }},
            {{
                0x1.396f877ffbc8fp-2,  // b0
                0x1.396f877ffbc8fp-1,  // b1
                0x1.396f877ffbc8fp-2,  // b2
                -0x1.d0ffbdac7a0e4p-3, // a1
                0x1.ce3dfcd62c2b1p-2,  // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_by2_numbers = {
            0x1.87a03cp+0f, // nominal latency
            0x1.1bcf94p+1f, // its deviation
            3571,           // the exact tail
            41,             // the practical tail
            0x1p-149f,      // the flush's residue
        };

        /// Order 4 at 0.1125 of the higher rate.
        static constexpr std::array<std::array<double, 5>, 2> k_by4_rows = {{
            {{
                0x1.32ad989f607ap-4,   // b0
                0x1.32ad989f607ap-3,   // b1
                0x1.32ad989f607ap-4,   // b2
                -0x1.e6a7ff6db02e5p-1, // a1
                0x1.fffb2ef581ad1p-3,  // a2
            }},
            {{
                0x1.89031923ef5c1p-4,  // b0
                0x1.89031923ef5c1p-3,  // b1
                0x1.89031923ef5c1p-4,  // b2
                -0x1.37d407bce663ap+0, // a1
                0x1.34299c0bc4754p-1,  // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_by4_numbers = {
            0x1.c552f2p+1f, // nominal latency
            0x1.2bbfe4p+1f, // its deviation
            5596,           // the exact tail
            63,             // the practical tail
            0x1p-149f,      // the flush's residue
        };

        /// Order 4 at 0.05625 of the higher rate.
        static constexpr std::array<std::array<double, 5>, 2> k_by8_rows = {{
            {{
                0x1.7fa7affcd7d37p-6,  // b0
                0x1.7fa7affcd7d37p-5,  // b1
                0x1.7fa7affcd7d37p-6,  // b2
                -0x1.6bf7c24e5742fp+0, // a1
                0x1.07e47a9c49805p-1,  // a2
            }},
            {{
                0x1.bf1d6151b0188p-6,  // b0
                0x1.bf1d6151b0188p-5,  // b1
                0x1.bf1d6151b0188p-6,  // b2
                -0x1.a82bce39c0aa5p+0, // a1
                0x1.883b489db757cp-1,  // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_by8_numbers = {
            0x1.d441b4p+2f, // nominal latency
            0x1.f40d74p+1f, // its deviation
            10662,          // the exact tail
            122,            // the practical tail
            0x1p-149f,      // the flush's residue
        };

        /// Order 8 at 0.225 of the higher rate.
        static constexpr std::array<std::array<double, 5>, 4> k_doubling_rows = {{
            {{
                0x1.b6c5235cb7fc2p-3,  // b0
                0x1.b6c5235cb7fc2p-2,  // b1
                0x1.b6c5235cb7fc2p-3,  // b2
                -0x1.457840185f69fp-3, // a1
                0x1.04666c59fad2ap-6,  // a2
            }},
            {{
                0x1.da4cda269492ap-3,  // b0
                0x1.da4cda269492ap-2,  // b1
                0x1.da4cda269492ap-3,  // b2
                -0x1.5fd33edea360ap-3, // a1
                0x1.920d4ef1eb565p-4,  // a2
            }},
            {{
                0x1.16e0903435addp-2,  // b0
                0x1.16e0903435addp-1,  // b1
                0x1.16e0903435addp-2,  // b2
                -0x1.9dbac824ab69fp-3, // a1
                0x1.2a5fa4e32c6c1p-2,  // a2
            }},
            {{
                0x1.6a20b2cb2990dp-2,  // b0
                0x1.6a20b2cb2990dp-1,  // b1
                0x1.6a20b2cb2990dp-2,  // b2
                -0x1.0c9e4058ce20ep-2, // a1
                0x1.5a9085c2ba323p-1,  // a2
            }},
        }};

        /// Its numbers, as `from_spec()` reports them.
        static constexpr catenae::biquad_numbers k_doubling_numbers = {
            0x1.8019d6p+1f, // nominal latency
            0x1.90f86ap+2f, // its deviation
            7283,           // the exact tail
            86,             // the practical tail
            0x1p-149f,      // the flush's residue
        };
    };

} // namespace detail


CATTOOLS_END_NAMESPACE

#endif // CATTOOLS_SUPPORT_OVERSAMPLING_TABLES_H
