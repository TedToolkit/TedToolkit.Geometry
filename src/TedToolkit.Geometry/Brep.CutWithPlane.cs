// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cutting and positive-side removal in SolidCore's topology/brep/cutting.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Cuts a boundary or wire body along a plane and keeps the negative side, including coplanar geometry.</summary>
    /// <param name="plane">A finite point and finite normal at least 1e-12 long. The normal is normalized before cutting.</param>
    /// <param name="cancellationToken">Cancels intersection, classification, and topology edits.</param>
    /// <returns>The retained geometry with open section edges, or this snapshot when the cut leaves it intact.</returns>
    /// <exception cref="ArgumentException">The plane is invalid.</exception>
    /// <exception cref="NotSupportedException">A cut section or curve form is unsupported.</exception>
    /// <exception cref="InvalidOperationException">A face fragment cannot be assigned to a side of the plane.</exception>
    /// <exception cref="ArithmeticException">The section cannot be represented at the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep CutWithPlane(Plane3d plane, CancellationToken cancellationToken = default)
    {
        if (!plane.Origin.IsFinite || plane.Normal.Length < Line3d.EffectiveZero || !plane.Normal.TryNormalizeDirection(out var normal))
            throw new ArgumentException("The cutting plane requires a finite origin and a finite normal at least 1e-12 long.", nameof(plane));
        cancellationToken.ThrowIfCancellationRequested();
        var zone = Tolerance > 0 ? Tolerance : DefaultTolerance;
        var discarded = new HashSet<BrepFaceId>();
        if (_faces.Length == 0)
            return FinishCut(this);

        var bounds = GetBounds(modelTolerance: zone);
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bounds = bounds.Union(face.Surface.GetControlNetBounds(zone));
        }
        var frame = Frame3d.FromPlane(normal, 0);
        var tool = new PlanarSurface3d(plane.Origin, frame.XAxis, frame.YAxis);
        var window = Bounds2d.Empty;
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var corner in bounds.GetCorners())
        {
            var height = ReadHeight(corner);
            low = Math.Min(low, height);
            high = Math.Max(high, height);
            window = window.Include(tool.GetParameters(corner));
        }
        if (high < -zone)
            return FinishCut(this, whollyRetained: true);
        if (low > zone)
            return CreateEmptyBody(Tolerance);

        var padding = Math.Max(zone, 64 * (double.BitIncrement(1d) - 1) * window.MaximumMagnitude);
        window = window.Expand(padding);
        if (!window.IsBounded || !window.Min.IsFinite || !window.Max.IsFinite ||
            !(window.Width > 0 && double.IsFinite(window.Width) && window.Height > 0 && double.IsFinite(window.Height)))
            throw new ArithmeticException("The projected cutting bounds exceed double precision.");

        var ids = Enumerable.Range(0, _faces.Length).Select(index => new BrepFaceId(index)).ToArray();
        var partition = SplitFaces(ids, [(tool, window)], cancellationToken)?.Body ?? this;
        for (var i = 0; i < partition._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (ClassifyFragment(partition, id) > 0)
                discarded.Add(id);
        }

        return FinishCut(partition);

        Brep FinishCut(Brep divided, bool whollyRetained = false)
        {
            var selected = whollyRetained ? divided : divided.FilterCutPlaneWires(new(plane.Origin, normal), zone, discarded, cancellationToken);
            Brep retained;
            if (discarded.Count != 0)
            {
                retained = selected.RemoveFacesCore([.. discarded], retainBoundary: false, out _, out _, out _,
                    cancellationToken, allowNoFaces: true);
            }
            else if (!ReferenceEquals(selected, divided))
            {
                var keep = Enumerable.Repeat(true, selected._faces.Length).ToArray();
                retained = BrepStitcher.JoinShellsAtSharedVertices(BrepStitcher.KeepFaces(selected, keep, keepRadialOrder: true));
            }
            else
                retained = divided;

            if (retained._faces.Length == 0 || ReferenceEquals(retained, this) && retained.IsManifoldSolid)
                return retained;
            cancellationToken.ThrowIfCancellationRequested();
            var sewn = BrepStitcher.StitchAndOrient(retained, zone);
            cancellationToken.ThrowIfCancellationRequested();
            if (!ReferenceEquals(sewn, retained))
                sewn = sewn.MatchSewnTrimIntervals(0, cancellationToken, makePortable: true);
            // Sewn and imprinted incidences can have reevaluated trim endpoints.
            return ReferenceEquals(sewn, retained) && ReferenceEquals(divided, this)
                ? sewn : sewn.UpdateTolerances(cancellationToken).Body;
        }

        double ReadHeight(Point3d point)
        {
            var height = point.OffsetFrom(plane.Origin).Dot(normal);
            return double.IsFinite(height) ? height : throw new ArithmeticException("A plane distance exceeds double precision.");
        }

        int ClassifyFragment(Brep body, BrepFaceId id)
        {
            var face = body.GetFace(id);
            var side = 0;
            var boundary = body.GetFaceBoundary(face);
            foreach (var vertex in boundary.Vertices)
                Include(body.GetVertex(vertex).Point);
            foreach (var edge in boundary.Edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var curve = body.GetEdge(edge);
                Include(curve.Curve.Evaluate(curve.Interval.Evaluate(.45678), SplineKnotSide.Right));
                Include(curve.Curve.Evaluate(curve.Interval.Evaluate(.65432), SplineKnotSide.Right));
            }
            if (body.TryGetFaceInteriorPoint(id, out var interior))
                Include(interior.Point);
            if (side != 0)
                return side;

            // A control hull in the plane's tolerance band certifies the ambiguous coplanar case.
            foreach (var point in face.Surface.ControlPoints)
                if (Math.Abs(ReadHeight(point)) > zone)
                    throw new InvalidOperationException($"Face {id.Index} has no resolvable side after cutting.");
            return 0;

            void Include(Point3d point)
            {
                var height = ReadHeight(point);
                if (Math.Abs(height) <= zone)
                    return;
                var current = Math.Sign(height);
                if (side != 0 && side != current)
                    throw new InvalidOperationException($"Face {id.Index} still crosses the cutting plane after imprinting.");
                side = current;
            }
        }
    }
}
