// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryAssembleAllConcaveLPrismRounds(ConcaveLPrismOutline prism, double radius, double reach, BSplineSurface upright,
        CylinderFaceLabel uprightLabel, CancellationToken token, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var axis = prism.Axis;
        var corners = prism.Corners;
        var height = prism.Height;
        var boundary = new ConcavePrismRoundBoundary(this, reach, token);
        var inward = new Vector3d[corners.Length];
        var sites = new ConcavePrismRoundSite[corners.Length];
        for (var i = 0; i < corners.Length; i++)
            inward[i] = axis.Cross(Unit(corners[(i + 1) % corners.Length].OffsetFrom(corners[i])));
        for (var i = 0; i < corners.Length; i++)
        {
            var previous = inward[(i + corners.Length - 1) % corners.Length];
            var next = inward[i];
            var sign = Math.Sign(previous.Cross(next).Dot(axis));
            var center = corners[i].Along(previous, sign * radius).Along(next, sign * radius);
            sites[i] = new(sign, center, center.Along(previous, -sign * radius), center.Along(next, -sign * radius), previous, next);
        }

        for (var i = 0; i < sites.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var site = sites[i];
            var start = site.Leave;
            var end = sites[(i + 1) % sites.Length].Enter;
            var wallNormal = inward[i].Scale(-1);
            boundary.AddPlane(prism.Walls[i], wallNormal, wallNormal,
                [Line(At(start, radius), At(end, radius)), Line(At(end, radius), At(end, height - radius)),
                 Line(At(end, height - radius), At(start, height - radius)), Line(At(start, height - radius), At(start, radius))]);

            if (site.Sign < 0)
            {
                // The isolated open operation places the axial coordinate along U. The cut is symmetric on that clock.
                var t = radius / height;
                var clipped = upright.Reparameterize(ConcavePrismUnitChart).Extract(new(t, 0, 1 - t, 1)).Reparameterize(ConcavePrismUnitChart);
                boundary.AddPatch(clipped, uprightLabel, point => site.Center.OffsetFrom(OnPlan(point)));
                continue;
            }
            var profile = Quarter(At(site.Enter, radius), At(corners[i], radius), At(site.Leave, radius));
            var form = BSplineSurface.CreateExtrusion(profile, axis.Scale(height - 2 * radius), SurfaceParameterAxis.V);
            var cylinder = CylinderFrame(At(site.Center, radius), inward[i].Scale(-1), axis);
            boundary.AddPatch(form, new CylinderFaceLabel(cylinder, radius), point => OnPlan(point).OffsetFrom(site.Center));
        }

        AddEnd(prism.NearCap, 0, -1);
        AddEnd(prism.FarCap, height, 1);
        var result = boundary.Build();
        if ((result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (38, 74, 38))
            return false;

        // The rational revolutions can put a cardinal endpoint one ulp from its shared vertex.
        // Seat the generated conic controls within a roundoff bound before checking the transported trims.
        var scale = result.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude);
        var budget = Math.Min(reach, scale * CertifiedGeometry.Gamma(1024));
        if (AlignGeneratedMitres(result, budget, token) is not { } aligned || !aligned.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        rounded = aligned;
        return true;

        void AddEnd(BrepFaceId capFace, double cap, double sense)
        {
            var station = cap - sense * radius;
            var up = axis.Scale(sense);
            var capBoundary = new List<BSplineCurve>(7);
            for (var i = 0; i < sites.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var next = sites[(i + 1) % sites.Length];
                var normal = inward[i];
                var start = sites[i].Leave;
                var end = next.Enter;
                var tangent = end.OffsetFrom(start);
                var rimStart = start.Along(normal, radius);
                var rimEnd = end.Along(normal, radius);
                var section = Quarter(At(start, station), At(start, cap), At(rimStart, cap));
                var center = At(rimStart, station);
                var direction = Unit(tangent);
                var cylinder = CylinderFrame(center, normal.Scale(-1), direction);
                boundary.AddPatch(BSplineSurface.CreateExtrusion(section, tangent), new CylinderFaceLabel(cylinder, radius),
                    point => RejectAxial(point.OffsetFrom(center), direction));
                capBoundary.Add(Line(At(rimStart, cap), At(rimEnd, cap)));

                if (next.Sign > 0)
                {
                    var ballCenter = At(next.Center, station);
                    var first = next.PreviousInward.Scale(-1);
                    var last = next.NextInward.Scale(-1);
                    var meridian = Quarter(ballCenter.Along(up, radius), ballCenter.Along(up.Add(first), radius), ballCenter.Along(first, radius));
                    // The quarter-revolution octant uses the same rational boundary parameter as the adjacent cylinders.
                    var ball = RevolveQuarter(meridian, ballCenter, Unit(first.Cross(last)));
                    if (!ball.LiesOnAnalyticSupport(new SphereSurface3d(Place(ballCenter), radius)))
                        throw new ArithmeticException("The convex corner does not certify its sphere support.");
                    boundary.AddPatch(ball, new BallPatchLabel(ballCenter, radius), point => point.OffsetFrom(ballCenter));
                    continue;
                }

                var reflexAxis = At(next.Center, station);
                var exit = next.Leave.Along(next.NextInward, radius);
                var major = 2 * radius;
                var corner = next.Center.Along(next.PreviousInward, major).Along(next.NextInward, major);
                var meridional = Quarter(At(next.Enter, station), At(next.Enter, cap), At(rimEnd, cap));
                var torus = RevolveQuarter(meridional, reflexAxis, axis.Scale(-1));
                var frame = CylinderFrame(reflexAxis, next.PreviousInward, axis);
                if (!torus.LiesOnAnalyticSupport(new TorusSurface3d(frame, major, radius)))
                    throw new ArithmeticException("The reflex corner does not certify its torus support.");
                boundary.AddPatch(torus, new TorusFaceLabel(frame, major, radius, Math.PI), point =>
                {
                    var radial = OnPlan(point).OffsetFrom(next.Center);
                    return point.OffsetFrom(reflexAxis).Subtract(Unit(radial).Scale(major));
                });
                capBoundary.Add(Quarter(At(rimEnd, cap), At(corner, cap), At(exit, cap)));
            }
            boundary.AddPlane(capFace, axis, up, capBoundary);
        }

        Point3d At(Point3d point, double station) => point.Along(axis, station);
        Point3d OnPlan(Point3d point) => point.Along(axis, -point.OffsetFrom(corners[0]).Dot(axis));
    }

    private static ParameterInterval ConcavePrismRoundClock => new(0, 1);
    private static Bounds2d ConcavePrismUnitChart => new(0, 0, 1, 1);
    private static Frame3d Place(Point3d point) => Frame3d.Identity.Translate(point.OffsetFrom(default));
    private static Vector3d Unit(Vector3d vector) => vector.TryNormalizeDirection(out var unit) ? unit :
        throw new ArithmeticException("A prism round direction is unresolved.");
    private static Frame3d CylinderFrame(Point3d origin, Vector3d radial, Vector3d axis) =>
        Frame3d.TryCreateFromStep(origin, axis, radial, out var frame) ? frame :
            throw new ArithmeticException("A prism round has no analytic frame.");
    private static Vector3d RejectAxial(Vector3d delta, Vector3d axis) => delta.Subtract(axis.Scale(delta.Dot(axis)));
    private static BSplineSurface RevolveQuarter(BSplineCurve section, Point3d center, Vector3d axis) =>
        BSplineSurface.CreateRevolution(section, center, axis, Math.PI / 2).Reparameterize(ConcavePrismUnitChart);
    private static BSplineCurve Line(Point3d from, Point3d to) => new(1, [from, to], [0, 0, 1, 1]);
    private static BSplineCurve Quarter(Point3d from, Point3d tangent, Point3d to) =>
        new(2, [from, tangent, to], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);

    private readonly record struct ConcavePrismRoundSite(int Sign, Point3d Center, Point3d Enter, Point3d Leave,
        Vector3d PreviousInward, Vector3d NextInward);

    private sealed class ConcavePrismRoundBoundary(Brep source, double reach, CancellationToken token)
    {
        private readonly BrepFace[] _planes = new BrepFace[source.Faces.Length];
        private readonly bool[] _planeReversals = new bool[source.Faces.Length];
        private readonly List<BrepVertex> _vertices = [];
        private readonly List<BrepEdge> _edges = [];
        private readonly List<BrepLoop> _loops = [];
        private readonly List<BrepFace> _roundFaces = [];
        private readonly Dictionary<(BrepVertexId Start, BrepVertexId End), BrepEdgeId> _spatialEdges = [];

        public void AddPlane(BrepFaceId id, Vector3d winding, Vector3d outward, IEnumerable<BSplineCurve> outline)
        {
            var support = source.GetFace(id);
            var plane = support.Plane!;
            var domain = support.ModeledDomain ?? support.NurbsForm.ActiveSurfaceBounds;
            var ordered = plane.Normal.Dot(winding) > 0 ? outline : outline.Reverse().Select(curve => curve.Reverse());
            var trims = ordered.Select(edge =>
            {
                var uv = edge.ControlPoints.ToArray().Select(Project).ToArray();
                return Trim(edge, new BSplineCurve(edge.Degree, uv, edge.Knots, edge.Weights));
            }).ToArray();
            _planes[id.Index] = support.WithLoops([AddLoop(trims)]);
            _planeReversals[id.Index] = plane.Normal.Dot(outward) < 0;

            Point3d Project(Point3d point)
            {
                var uv = plane.GetParameters(point);
                var u = domain.U.Clamp(uv.X);
                var v = domain.V.Clamp(uv.Y);
                if (plane.Evaluate(u, v).OffsetFrom(point).Length > reach)
                    throw new ArithmeticException("A retained planar chart cannot contain the round boundary.");
                return new(u, v, 0);
            }
        }

        public void AddPatch(BSplineSurface surface, IBrepFaceLabel label, Func<Point3d, Vector3d> outward)
        {
            if (surface.ActiveSurfaceBounds != ConcavePrismUnitChart)
                throw new ArithmeticException("A patch does not use the round chart.");
            var (point, du, dv) = surface.EvaluateWithDerivatives(.5, .5);
            if (!du.TryNormalizeDirection(out var u) || !dv.TryNormalizeDirection(out var v))
                throw new ArithmeticException("A patch has no tangent frame.");
            var alignment = u.Cross(v).Dot(Unit(outward(point)));
            if (!(Math.Abs(alignment) >= .5))
                throw new ArithmeticException("A patch has no outward orientation.");
            if (alignment < 0)
                surface = surface.ReverseU();
            Point3d a = new(0, 0, 0), b = new(1, 0, 0), c = new(1, 1, 0), d = new(0, 1, 0);
            BrepTrim[] trims = [Trim(surface.CreateIsoCurveAtV(0), Line(a, b)), Trim(surface.CreateIsoCurveAtU(1), Line(b, c)),
                Trim(surface.CreateIsoCurveAtV(1).Reverse(), Line(c, d)), Trim(surface.CreateIsoCurveAtU(0).Reverse(), Line(d, a))];
            _roundFaces.Add(new(surface, [AddLoop(trims)], firstSideIsReversed: false, surfaceLabel: label));
        }

        public Brep Build()
        {
            var faces = _planes.Concat(_roundFaces).ToArray();
            var outer = Enumerable.Range(0, faces.Length).Select(i => new BrepFaceUse(new(i), i < _planes.Length && _planeReversals[i])).ToArray();
            var inner = Array.ConvertAll(outer, use => new BrepFaceUse(use.Face, !use.IsReversed));
            return new(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), faces,
                [new(new(0), outer), new(new(1), inner)], [new(true, [new(0)]), new(false, [new(1)])], source.Tolerance);
        }

        private BrepTrim Trim(BSplineCurve spatial, BSplineCurve pcurve)
        {
            var start = Vertex(spatial.ControlPoints[0]);
            var end = Vertex(spatial.ControlPoints[^1]);
            if (start == end)
            {
                foreach (var point in spatial.ControlPoints)
                    if (point.OffsetFrom(_vertices[start.Index].Point).Length > reach)
                        throw new ArithmeticException("A round patch boundary is not a collapsed pole.");
                return new(null, start, false, pcurve);
            }
            if (_spatialEdges.TryGetValue((start, end), out var id))
                return Match(id, false);
            if (_spatialEdges.TryGetValue((end, start), out id))
                return Match(id, true);
            id = new(_edges.Count);
            _spatialEdges.Add((start, end), id);
            _edges.Add(new(spatial, ConcavePrismRoundClock, start, end));
            return new(id, null, false, pcurve);

            BrepTrim Match(BrepEdgeId edge, bool reversed)
            {
                var clock = ConcavePrismRoundClock;
                if (!_edges[edge.Index].Curve.TryBoundCorrespondenceGap(clock, spatial, clock, out var gap, reversed, token) || gap > reach)
                    throw new ArithmeticException("The two round patches do not certify the same boundary curve on the shared clock.");
                return new(edge, null, reversed, reversed ? pcurve.Reverse() : pcurve);
            }
        }

        private BrepVertexId Vertex(Point3d point)
        {
            for (var i = 0; i < _vertices.Count; i++)
                if (_vertices[i].Point.OffsetFrom(point).Length <= reach / 16)
                    return new(i);
            var id = new BrepVertexId(_vertices.Count);
            _vertices.Add(new(point));
            return id;
        }

        private BrepLoopId AddLoop(BrepTrim[] trims)
        {
            var id = new BrepLoopId(_loops.Count);
            _loops.Add(new(trims));
            return id;
        }
    }
}
