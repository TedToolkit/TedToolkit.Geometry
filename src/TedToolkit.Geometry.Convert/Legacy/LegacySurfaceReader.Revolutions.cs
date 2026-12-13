// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rotational surface record layouts in surface/surf_of_revolution/p3.rs and the derived readers.

using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

public static partial class LegacySurfaceReader
{
    private static (ISurface3d Surface, Bounds2d Domain) ReadRevolution(ref LegacyDatabaseReader reader,
        long type, ulong version, int depth)
    {
        var kind = type switch
        {
            ConeType => LegacyRevolutionKind.Cone,
            CylinderType => LegacyRevolutionKind.Cylinder,
            SphereType => LegacyRevolutionKind.Sphere,
            TorusType => LegacyRevolutionKind.Torus,
            _ => LegacyRevolutionKind.Revolution,
        };
        var radius = 0.0;
        var radialParameter = 0.0;
        var insideOut = false;
        if (kind != LegacyRevolutionKind.Revolution)
        {
            radius = reader.ReadDouble();
            reader.SkipLine();
            if (kind != LegacyRevolutionKind.Sphere)
            {
                radialParameter = reader.ReadDouble();
                reader.SkipLine();
            }
            insideOut = reader.ReadFlag();
            reader.SkipLine();
        }
        var makesGeneratorSpline = reader.ReadFlag();
        reader.SkipLine();
        var planar = reader.ReadFlag();
        reader.SkipLine();
        var origin = reader.ReadVector().AsPoint();
        var x = reader.ReadVector();
        var y = reader.ReadVector();
        if (!Frame3d.TryCreate(origin, x, y, out var frame))
            throw reader.Invalid("The revolution placement does not have finite directions.");
        var stepDomain = reader.ReadDomain();
        var swapsSplineAxes = reader.ReadFlag();
        reader.SkipLine();
        reader.SkipLine(); // ASCII generator label.
        var generator = LegacyCurveReader.ReadGenerator(ref reader, version, depth + 1, out var generatorSplineMetadata,
            onlySpatialSplineMetadata: true);
        reader.SkipLine(); // ASCII polar converter label.
        var (conversion, sweep) = LegacyCurveReader.ReadPolarConversion(ref reader, version, depth, allowOwnedCurve: true);
        var (spline, splineDomain) = ReadSpline(ref reader, version, out var form, out var knotType);
        return (new LegacyRevolutionSurface(kind, frame, stepDomain, radius, radialParameter, insideOut, makesGeneratorSpline,
            planar, swapsSplineAxes, generator, conversion, sweep, spline, splineDomain, (long)form, (long)knotType,
            kind == LegacyRevolutionKind.Revolution ? generatorSplineMetadata : null), splineDomain);
    }
}
