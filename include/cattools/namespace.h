//
// Copyright 2026 Timothy Place

/// @file
/// @brief `CATTOOLS_BEGIN_NAMESPACE` and `CATTOOLS_END_NAMESPACE`: CatTools' namespace, opened
/// and closed as catenae opens its own, so a file's contents stand at the left margin.
///
/// Inside `cattools` is an inline namespace named for catenae's check level, its public word
/// `CATENAE_CHECKS_NAMESPACE` (catenae's `docs/contracts/outside.md`), so that what CatTools builds
/// at one level does not link into an image built at the other, as catenae's own code does not.
/// A name is still written `cattools::name`.

#ifndef CATTOOLS_NAMESPACE_H
#define CATTOOLS_NAMESPACE_H

#include "catenae/namespace.h"

/// Opens `cattools`, and inside it the check level's inline namespace.
#define CATTOOLS_BEGIN_NAMESPACE                                                                                       \
    namespace cattools {                                                                                               \
        inline namespace CATENAE_CHECKS_NAMESPACE {

/// Closes what `CATTOOLS_BEGIN_NAMESPACE` opened.
#define CATTOOLS_END_NAMESPACE                                                                                         \
    }                                                                                                                  \
    }

#endif // CATTOOLS_NAMESPACE_H
