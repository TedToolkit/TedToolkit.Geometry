// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/contact.rs::ball and the strict cylindrical support in cylindrical_depth.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    private static BrepPenetrationDepth? AnalyticDepth(Brep first, Brep second, PenetrationWork work)
    {
        if (first.Faces[0].SurfaceLabel is SphereFaceLabel a && second.Faces[0].SurfaceLabel is SphereFaceLabel b &&
            Ball(first, a) && Ball(second, b))
        {
            var x = a.Frame.Origin;
            var y = b.Frame.Origin;
            var distance = Root(((Interval)x.X - y.X).Square() + ((Interval)x.Y - y.Y).Square() +
                ((Interval)x.Z - y.Z).Square());
            // The nearest radius on a spherical boundary at distance d from the
            // other center is |d - r|. Either directed clearance may be larger.
            var intoA = (Interval)a.Radius - Absolute(distance - b.Radius);
            var intoB = (Interval)b.Radius - Absolute(distance - a.Radius);
            return new(Math.Max(0, Math.Max(intoA.Low, intoB.Low)), Math.Max(0, Math.Max(intoA.High, intoB.High)));
        }

        if (first.Faces[0].SurfaceLabel is CylinderFaceLabel left &&
            second.Faces[0].SurfaceLabel is CylinderFaceLabel right &&
            left.Frame == right.Frame && left.Radius > 1e-12 && right.Radius > 1e-12 &&
            first.Faces[0].Surface.DomainV is (0, var height) && height > 1e-12 &&
            second.Faces[0].Surface.DomainV == (0d, height) &&
            MatchesSolid(first, BrepPrimitives.CreateCylinder(left.Frame, left.Radius, height), work) &&
            MatchesSolid(second, BrepPrimitives.CreateCylinder(right.Frame, right.Radius, height), work))
        {
            // Equal cap stations and common axis. Only the smaller wall can be inside.
            // At mid-height it attains the lesser of wall clearance and cap clearance.
            var radial = Absolute((Interval)left.Radius - right.Radius);
            var axial = (Interval)height * .5;
            return new(Math.Max(0, Math.Min(radial.Low, axial.Low)), Math.Min(radial.High, axial.High));
        }
        return null;

        bool Ball(Brep body, SphereFaceLabel sphere) =>
            body.Faces.Length == 1 && sphere.Radius > 1e-12 &&
            (MatchesSolid(body, BrepPrimitives.CreateSphere(sphere.Frame, sphere.Radius), work) ||
             MatchesSolid(body, BrepPrimitives.CreateSphere(sphere.Frame, -sphere.Radius), work));

        static Interval Absolute(Interval value) => new(value.Low <= 0 && value.High >= 0 ? 0 :
            Math.Min(Math.Abs(value.Low), Math.Abs(value.High)), value.Magnitude);
    }

    // The analytic label nominates a support only. Require the complete primitive's
    // natural chart, rational net and oriented UV boundary including its cap trims.
    private static bool MatchesSolid(Brep body, Brep reference, PenetrationWork work)
    {
        if (body.Faces.Length != reference.Faces.Length || body.GetMaterialCensus() != (1, 0))
            return false;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            work.Poll();
            var face = body.Faces[i];
            var expected = reference.Faces[i];
            var a = face.Surface;
            var b = expected.Surface;
            if (face.Loops.Length != 1 || a.DegreeU != b.DegreeU || a.DegreeV != b.DegreeV ||
                !a.KnotsU.SequenceEqual(b.KnotsU) || !a.KnotsV.SequenceEqual(b.KnotsV) ||
                !a.Weights.SequenceEqual(b.Weights) || !a.ControlPoints.SequenceEqual(b.ControlPoints))
                return false;
            var loop = body.GetLoop(face.Loops[0]);
            var natural = reference.GetLoop(expected.Loops[0]);
            if (loop.TrimCount != natural.TrimCount)
                return false;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                work.Poll();
                var found = loop.GetTrim(j);
                var authored = natural.GetTrim(j);
                if (found.IsReversed != authored.IsReversed || !SameTrim(found.ParameterCurve, authored.ParameterCurve))
                    return false;
            }
        }
        return true;

        static bool SameTrim(ICurve3d first, ICurve3d second) => (first, second) switch
        {
            (LineSegment3d line, LineSegment3d other) => line == other,
            (BSplineCurve curve, BSplineCurve other) => curve.Degree == other.Degree &&
                curve.Knots.SequenceEqual(other.Knots) && curve.Weights.SequenceEqual(other.Weights) &&
                curve.ControlPoints.SequenceEqual(other.ControlPoints),
            _ => false,
        };
    }

    private static Interval Root(Interval value) =>
        Interval.Outward(Math.Sqrt(Math.Max(0, value.Low)), Math.Sqrt(Math.Max(0, value.High)));
}
