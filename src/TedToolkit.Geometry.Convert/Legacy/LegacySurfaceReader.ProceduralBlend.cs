// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ProceduralBlend::read_from_db in surface/procedural_blend.rs.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry.Convert;

public static partial class LegacySurfaceReader
{
    private const double ArchivedStationTolerance = 1e-9;
    private const double EqualAreaThumbweight = 2;
    private static readonly ConditionalWeakTable<ProceduralBlendSurface3d, StoredPlaneCylinderBlend> StoredPlaneCylinderBlends = new();

    internal sealed record StoredPlaneCylinderBlend(LegacyPlanarSurface Plane, LegacyRevolutionSurface Cylinder);

    internal static bool TryGetStoredPlaneCylinderBlend(ProceduralBlendSurface3d blend,
        [NotNullWhen(true)] out StoredPlaneCylinderBlend? supports) => StoredPlaneCylinderBlends.TryGetValue(blend, out supports);

    private static (ISurface3d, Bounds2d) ReadProceduralBlend(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var order = reader.ReadInt64();
        var swapped = reader.ReadFlag();
        var hasLaw = reader.ReadFlag();
        reader.SkipLine();
        var sideA = reader.ReadDouble();
        var sideB = reader.ReadDouble();
        var offsetA = reader.ReadDouble();
        var offsetB = reader.ReadDouble();
        var thumbweight = reader.ReadDouble();
        var bound = reader.ReadDouble();
        var offsetS = reader.ReadDouble();
        var scaleS = reader.ReadDouble();
        var offsetT = reader.ReadDouble();
        var scaleT = reader.ReadDouble();
        reader.SkipLine();
        if (order is < 0 or > 4 || hasLaw && order != 1 || sideA is not (-1 or 1) || sideB is not (-1 or 1) ||
            !hasLaw && (offsetA <= 0 || offsetB <= 0 || order == 1 && offsetA != offsetB) ||
            bound <= 0 || scaleS == 0 || scaleT == 0)
            throw reader.Invalid("A procedural blend has an invalid order, side, offset, bound, or parameter map.");
        var map = new ProceduralBlendParameterMap(new(offsetS, offsetT), new(scaleS, scaleT), swapped);
        var chamfer = order == 0 ? ReadProceduralChamfer(ref reader) : null;

        var first = ReadBlendSupport(ref reader, version, depth + 1, sideA * (hasLaw ? 1 : offsetA), out var storedFirst);
        var second = ReadBlendSupport(ref reader, version, depth + 1, sideB * (hasLaw ? 1 : offsetB), out var storedSecond);
        var leader = ReadBlendSpline(ref reader, version, depth + 1);
        var seedA = ReadBlendSeed(ref reader, version, depth + 1);
        var seedB = ReadBlendSeed(ref reader, version, depth + 1);
        var law = hasLaw ? ReadBlendSpline(ref reader, version, depth + 1) switch
        {
            BSplineCurve spline => spline,
            HomogeneousBSplineCurve spline when spline.TryToBSplineCurve(out var cartesian) => cartesian,
            _ => throw reader.Invalid("The radius law requires a finite spline with positive weights."),
        } : null;
        // The embedded net has no type header.
        var (stored, domain) = ReadSpline(ref reader, version);
        var net = RequireCartesianSpline(stored);
        ProceduralBlendDefinition3d definition;
        if (chamfer is not null)
        {
            if (!chamfer.MatchesNormalOffsets(first.SignedOffset, second.SignedOffset))
                throw reader.Invalid("The archived chamfer offsets disagree with its sizes.");
            var leaderDomain = ExactRoundBuilder.ReadRoundDefinitionDomain(first, second, leader, seedA, seedB);
            definition = new ChamferSurface3d(first, second, leader, seedA, seedB, chamfer, leaderDomain, ArchivedStationTolerance);
        }
        else if (order == 1)
            definition = ExactRoundBuilder.CreateCircularRoundSurface(first, second, leader, seedA, seedB, law,
                ArchivedStationTolerance);
        else
            definition = ExactRoundBuilder.CreateHighOrderRoundSurface(first, second, leader, seedA, seedB, (int)order,
                thumbweight == EqualAreaThumbweight ? null : thumbweight, ArchivedStationTolerance);

        var start = map.ToDefinition(domain.Min.X, domain.Min.Y).Y;
        var end = map.ToDefinition(domain.Max.X, domain.Max.Y).Y;
        var continues = Math.Min(start, end) < 0 || Math.Max(start, end) > 1;
        var blend = new ProceduralBlendSurface3d(definition, net, bound, map, continues);
        // Evaluation normalizes the two supports; export also needs their authored database charts.
        if (order == 2 && storedFirst is LegacyPlanarSurface plane &&
            storedSecond is LegacyRevolutionSurface { Kind: LegacyRevolutionKind.Cylinder } cylinder)
            StoredPlaneCylinderBlends.Add(blend, new(plane, cylinder));
        return (blend, domain);
    }

    private static ExactChamfer ReadProceduralChamfer(ref LegacyDatabaseReader reader)
    {
        var kind = reader.ReadInt64();
        var a = reader.ReadDouble();
        var b = reader.ReadDouble();
        var wedge = reader.ReadDouble();
        reader.SkipLine();
        return kind switch
        {
            0 => new SetbackChamfer(a, b, wedge),
            1 => new AngledChamfer(a, b, wedge),
            2 => new ChordChamfer(a, wedge),
            _ => throw reader.Invalid("The archived chamfer size kind is invalid."),
        };
    }

    private static RollingBallSupport ReadBlendSupport(ref LegacyDatabaseReader reader, ulong version, int depth, double offset,
        out ISurface3d support)
    {
        reader.SkipLine(); // The support label in the ASCII record.
        (support, _) = ReadSurface(ref reader, version, depth);
        if (support is LegacyPlanarSurface plane)
            return new(new PlanarSurface3d(plane.Frame.Origin, plane.Frame.XAxis.Scale(plane.Scales.X),
                plane.Frame.YAxis.Scale(plane.Scales.Y)), offset);
        if (support is LegacyRevolutionSurface revolution)
        {
            var kind = revolution.Kind switch
            {
                LegacyRevolutionKind.Cylinder => RollingBallSplineKind.Cylinder,
                LegacyRevolutionKind.Cone => RollingBallSplineKind.Cone,
                LegacyRevolutionKind.Sphere => RollingBallSplineKind.Sphere,
                LegacyRevolutionKind.Torus => RollingBallSplineKind.Torus,
                _ => RollingBallSplineKind.Free,
            };
            return RollingBallSupport.FromSplineForm(RequireCartesianSpline(revolution.StoredSpline), offset, kind);
        }
        if (support is LegacyExtrusionSurface extrusion)
            return RollingBallSupport.FromSplineForm(RequireCartesianSpline(extrusion.StoredSpline), offset,
                RollingBallSplineKind.Extrusion, extrusion.SwapsSplineAxes ? SurfaceParameterAxis.U : SurfaceParameterAxis.V);
        return new(support, offset);
    }

    private static ICurve3d ReadBlendSpline(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        reader.SkipLine(); // The leader, seed or law label in the ASCII record.
        var curve = LegacyCurveReader.ReadCurve(ref reader, version, depth);
        return curve is BSplineCurve or HomogeneousBSplineCurve ? curve :
            throw reader.Invalid("A procedural blend definition curve must be a B-spline.");
    }

    private static ICurve2d ReadBlendSeed(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var curve = ReadBlendSpline(ref reader, version, depth);
        if (curve is BSplineCurve polynomial && polynomial.Weights.IsEmpty)
        {
            var points = new Point2d[polynomial.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = new(polynomial.ControlPoints[i].X, polynomial.ControlPoints[i].Y);
            return new BSplineCurve2d(polynomial.Degree, points, polynomial.Knots);
        }
        var homogeneous = curve is BSplineCurve rational ? rational.ToHomogeneousCurve() : (HomogeneousBSplineCurve)curve;
        var controls = new HomogeneousPoint2d[homogeneous.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var p = homogeneous.ControlPoints[i];
            controls[i] = new(new(p.Numerator.X, p.Numerator.Y), p.Weight);
        }
        return new HomogeneousBSplineCurve2d(homogeneous.Degree, controls, homogeneous.Knots);
    }
}
