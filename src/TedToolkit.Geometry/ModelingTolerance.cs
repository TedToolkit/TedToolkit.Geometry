// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

internal static class ModelingTolerance
{
    // The shared zone thresholds for a nonnegative size estimate (geom/tol.rs).
    internal static double ZoneFromSize(double estimate) => estimate switch
    {
        >= .5 and <= 500 => 1e-5,
        >= 500 and <= 50000 => 1e-4,
        >= .005 and <= .5 => 1e-6,
        >= 50000 and <= 5e6 => 1e-3,
        >= .00005 and <= .005 => 1e-7,
        _ => Math.Pow(10, Math.Floor(Math.Log10(estimate) / 2)) * Brep.DefaultTolerance,
    };
}
