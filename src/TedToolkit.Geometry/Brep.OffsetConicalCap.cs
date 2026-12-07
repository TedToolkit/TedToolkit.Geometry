// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the one-edge vertex cap in solidcore/src/offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep CapConicalOffset(BrepEdgeId rimId, bool wallReversed, Point3d center, Frame3d coneFrame,
        double axialShift, double distance)
    {
        var rim = GetEdge(rimId);
        if (rim.StartVertex is not { } rimVertex || rim.EndVertex != rimVertex || rim.Curve is not BSplineCurve circle)
            throw new ArithmeticException("The spherical offset cap requires a closed rim.");

        var radius = Math.Abs(distance);
        var axis = coneFrame.ZAxis;
        var ringCenter = center.Along(axis, axialShift);
        var pole = center.Along(axis, Math.CopySign(radius, axialShift));
        var cosine = Math.Abs(axialShift) / radius;
        var middleWeight = Math.Sqrt((1 + cosine) / 2);
        var poleFirst = !wallReversed;
        var ringRow = poleFirst ? 2 : 0;
        var tipRow = 2 - ringRow;
        var points = new Point3d[circle.ControlPoints.Length * 3];
        var weights = new double[points.Length];
        for (var i = 0; i < circle.ControlPoints.Length; i++)
        {
            var control = circle.ControlPoints[i];
            var index = 3 * i;
            // The middle conic control is the intersection of the rim and pole tangents.
            points[index + ringRow] = control;
            points[index + 1] = pole.Along(control.OffsetFrom(ringCenter), 1 / (1 + cosine));
            points[index + tipRow] = pole;
            weights[index + ringRow] = weights[index + tipRow] = circle.Weights[i];
            weights[index + 1] = circle.Weights[i] * middleWeight;
        }
        var surface = new BSplineSurface(circle.Degree, 2, points, circle.Knots, [0, 0, 0, 1, 1, 1], weights);
        var u0 = circle.DomainStart;
        var u1 = circle.DomainEnd;
        var seam = surface.CreateIsoCurveAtU(u0);
        var seamId = new BrepEdgeId(_edges.Length);
        var tipId = new BrepVertexId(_vertices.Length);
        var cap = new BrepFace(surface, [new(_loops.Length)], firstSideIsReversed: false, surfaceLabel:
            new SphereFaceLabel(coneFrame.Translate(center.OffsetFrom(coneFrame.Origin)), radius));
        BrepTrim[] boundary =
        [
            End(0, reversed: false),
            new(seamId, null, false, Uv(u1, 0, u1, 1)),
            End(1, reversed: true),
            new(seamId, null, true, Uv(u0, 0, u0, 1)),
        ];
        var meridian = new BrepEdge(seam, new(0, 1), poleFirst ? tipId : rimVertex, poleFirst ? rimVertex : tipId);
        var radial = _authoredRadialUses is null ? null : (BrepEdgeUseReference[]?[])[.. _authoredRadialUses, null];
        return new([.. _vertices, new(pole)], [.. _edges, meridian], [.. _loops, new(boundary)], [.. _faces, cap],
            [new(new(0), [new(new(0), false), new(new(1), false), new(new(0), true), new(new(1), true)])],
            _regions, radial, tolerance: Tolerance);

        BrepTrim End(double v, bool reversed)
        {
            var curve = Uv(u0, v, u1, v);
            if ((v == 0) != poleFirst)
                return new(rimId, null, reversed, curve.ToBSplineCurve().Reparameterize(rim.Interval));
            return new(null, tipId, false, reversed ? Uv(u1, v, u0, v) : curve);
        }

        static LineSegment3d Uv(double startU, double startV, double endU, double endV) =>
            new(new(startU, startV, 0), new(endU, endV, 0));
    }
}
