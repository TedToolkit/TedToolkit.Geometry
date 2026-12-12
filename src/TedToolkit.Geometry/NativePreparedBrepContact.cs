// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/contact.rs::{Prepared,bracket,meets_prepared,boundary_distance}.

using static TedToolkit.Geometry.CertifiedGeometry;
using Piece = TedToolkit.Geometry.BSplineSurface.ContactPiece;

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    private const int PairLimit = 1 << 16;
    private const int WitnessProjections = 6;
    private readonly Brep _body;
    private readonly Face[] _faces;
    private readonly Bounds3d _bounds;

    internal NativePreparedBrepContact(Brep body)
    {
        if (body.Faces.IsEmpty)
            throw new InvalidOperationException("A body contact query requires at least one face in each snapshot.");
        _body = body;
        _faces = new Face[body.Faces.Length];
        var bounds = Bounds3d.Empty;
        for (var i = 0; i < _faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            _faces[i] = new(body, id, body.GetFace(id));
            bounds = bounds.Union(body.GetFaceBounds(id, modelTolerance: body.Tolerance));
        }
        _bounds = bounds;
    }

    internal BrepBoundaryDistance GetBoundaryDistance(Brep other, double accuracy, bool cylinderPair)
    {
        var search = new BracketSearch(this, new(other));
        // query/contact.rs::boundary_distance also compares the initial infinite upper bound.
        return search.Run(cylinderPair
            ? distance => distance.UpperBound - distance.LowerBound <= accuracy * Math.Max(distance.UpperBound, 1)
            : distance => distance.MeetsWidth(accuracy), double.PositiveInfinity);
    }

    internal BrepContactResult ClassifyContact(Brep other, double tolerance)
    {
        var second = new NativePreparedBrepContact(other);
        var search = new BracketSearch(this, second);
        var distance = search.Run(d => d.UpperBound <= tolerance || d.LowerBound > tolerance, tolerance);
        if (distance.UpperBound <= tolerance)
            return new(BrepContactKind.Meets, distance);
        if (distance.LowerBound <= tolerance)
            return new(BrepContactKind.Undetermined, distance);

        var secondInFirst = FindMaterialContainment(other, search.SecondPatches, this);
        var firstInSecond = FindMaterialContainment(_body, search.FirstPatches, second);
        var kind = firstInSecond == true || secondInFirst == true ? BrepContactKind.Meets :
            firstInSecond == false && secondInFirst == false ? BrepContactKind.Separated : BrepContactKind.Undetermined;
        return new(kind, distance);
    }

    private sealed class Face
    {
        private readonly CertifiedFaceTrims? _trims;

        internal Face(Brep body, BrepFaceId id, BrepFace entity)
        {
            Body = body;
            Id = id;
            Surface = entity.Surface;
            NaturalSurface = entity.NurbsForm;
            Plane = entity.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(NaturalSurface, relativeTolerance: 0);
            Domain = entity.ModeledDomain ?? Surface.ActiveSurfaceBounds;
            ZoneTolerance = entity.Tolerance == 0 ? body.Tolerance : entity.Tolerance;
            DefinitionDeviation = entity.ProceduralBlend?.FormDeviationBound ?? entity.ProceduralSweep?.FormDeviationBound;
            // Prepared::new reads the current UV curves before witness classification
            // can make additional trims available on the body for a later preparation.
            if (body.HasNativePreparedUvTrims(id, entity))
                _trims = CertifiedFaceTrims.TryCreate(body, entity);
        }

        internal Brep Body { get; }
        internal BrepFaceId Id { get; }
        internal BSplineSurface Surface { get; }
        internal BSplineSurface NaturalSurface { get; }
        internal PlanarSurface3d? Plane { get; }
        internal Bounds2d Domain { get; }
        internal double ZoneTolerance { get; }
        internal double? DefinitionDeviation { get; }

        internal bool ProvesOutside(Piece piece) =>
            _trims is { } trims && !trims.ContactTrimBoxOverlaps(piece.Domain) &&
            ReadLocation(piece.Midpoint) == BrepFacePointLocation.Outside;

        internal BrepFacePointLocation? ReadLocation(Point2d uv)
        {
            try
            {
                return Body.ClassifyFaceUv(Id, uv, Math.Max(Brep.DefaultTolerance, ZoneTolerance)).Location;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }

        internal double ReadSupportDistanceLowerBound(Point3d point, double want) =>
            DefinitionDeviation is { } maximum
                ? Surface.GetDefinitionDistanceLowerBound(point, want, Domain, maximum, null)
                : Surface.GetDistanceLowerBound(point, want, Domain);
    }

    private sealed record Patch(Face Face, Piece Hull)
    {
        internal Patch? WithHull(Piece child) => Face.ProvesOutside(child) ? null : new(Face, child);
    }

    private sealed partial class BracketSearch
    {
        // Rust BinaryHeap keeps equal parents and goes to the right child when the two
        // children compare equally during pop. Symmetric contact pairs often tie.
        private readonly List<QueuedPair> _queue = [];
        private int _pairsMade;
        private double _upper = double.PositiveInfinity;
        private BrepBoundaryWitness? _witness;

        internal BracketSearch(NativePreparedBrepContact first, NativePreparedBrepContact second)
        {
            var bounds = first._bounds.Union(second._bounds);
            var origin = new Point3d(.5 * (bounds.Min.X + bounds.Max.X), .5 * (bounds.Min.Y + bounds.Max.Y),
                .5 * (bounds.Min.Z + bounds.Max.Z));
            if (!origin.IsFinite)
                throw new ArithmeticException("The common boundary distance frame is not finite.");
            FirstPatches = CreatePatches(first, origin);
            SecondPatches = CreatePatches(second, origin);
            foreach (var a in FirstPatches)
            foreach (var b in SecondPatches)
            {
                if (_pairsMade == PairLimit)
                {
                    _queue.Clear();
                    return;
                }
                Enqueue(new(a, b), null);
            }
        }

        internal Patch[] FirstPatches { get; }
        internal Patch[] SecondPatches { get; }

        internal BrepBoundaryDistance Run(Func<BrepBoundaryDistance, bool> stop, double seed)
        {
            if (_queue.Count == 0)
                return ReadDistance(0);
            foreach (var pair in _queue.Where(pair => pair.Lower <= seed).OrderBy(pair => pair.Lower))
            {
                if (pair.Lower < _upper)
                    ImproveWitness(pair.Value);
                if (stop(ReadDistance(0)))
                    break;
            }

            while (_queue.Count != 0)
            {
                var (pair, lower) = Pop();
                if (stop(ReadDistance(lower)) || _pairsMade >= PairLimit)
                    return ReadDistance(lower);
                if (lower < _upper)
                    ImproveWitness(pair);

                var splitFirst = pair.First.Hull.Size >= pair.Second.Hull.Size;
                var patch = splitFirst ? pair.First : pair.Second;
                Vector3d? axis = _witness is { } witness ? witness.Second.Point.OffsetFrom(witness.First.Point) : null;
                foreach (var hull in patch.Hull.Quarters())
                    if (patch.WithHull(hull) is { } child)
                        Enqueue(splitFirst ? new(child, pair.Second) : new(pair.First, child), axis);
            }
            return ReadDistance(double.PositiveInfinity);
        }

        private void Enqueue(Pair pair, Vector3d? axis)
        {
            _queue.Add(new(pair, ReadPairLower(pair, axis)));
            _pairsMade++;
            SiftUp(_queue.Count - 1);
        }

        private QueuedPair Pop()
        {
            var first = _queue[0];
            var last = _queue[^1];
            _queue.RemoveAt(_queue.Count - 1);
            if (_queue.Count == 0)
                return first;

            var hole = 0;
            for (var child = 1; child < _queue.Count; child = 2 * hole + 1)
            {
                if (child + 1 < _queue.Count && _queue[child].Lower >= _queue[child + 1].Lower)
                    child++;
                _queue[hole] = _queue[child];
                hole = child;
            }
            _queue[hole] = last;
            SiftUp(hole);
            return first;
        }

        private void SiftUp(int index)
        {
            var entry = _queue[index];
            while (index > 0)
            {
                var parent = (index - 1) / 2;
                if (entry.Lower >= _queue[parent].Lower)
                    break;
                _queue[index] = _queue[parent];
                index = parent;
            }
            _queue[index] = entry;
        }

        private static double ReadPairLower(Pair pair, Vector3d? axis)
        {
            var a = pair.First.Hull;
            var b = pair.Second.Hull;
            var x = Gap(a.Box.Min.X, a.Box.Max.X, b.Box.Min.X, b.Box.Max.X);
            var y = Gap(a.Box.Min.Y, a.Box.Max.Y, b.Box.Min.Y, b.Box.Max.Y);
            var z = Gap(a.Box.Min.Z, a.Box.Max.Z, b.Box.Min.Z, b.Box.Max.Z);
            var lower = Math.Sqrt(x * x + y * y + z * z) * (1 - Gamma(5));
            if (axis is { } direction)
            {
                var length = Math.Sqrt(direction.LengthSquared) * (1 + Gamma(4));
                if (length > 0 && double.IsFinite(length))
                {
                    var (a0, a1) = a.ExtentAlong(direction);
                    var (b0, b1) = b.ExtentAlong(direction);
                    lower = Math.Max(lower, Gap(a0, a1, b0, b1) / length * (1 - Gamma(2)));
                }
            }
            return Math.Max(0, lower - (pair.First.Face.DefinitionDeviation ?? 0) - (pair.Second.Face.DefinitionDeviation ?? 0));
        }

        private BrepBoundaryDistance ReadDistance(double lower) => new(Math.Min(lower, _upper), _upper, _witness);

        private static double Gap(double a0, double a1, double b0, double b1)
        {
            var gap = Math.Max(0, Math.Max(b0 - a1, a0 - b1));
            return Math.Max(0, gap - Gamma(1) * (Math.Abs(a0) + Math.Abs(a1) + Math.Abs(b0) + Math.Abs(b1)));
        }

        private static Patch[] CreatePatches(NativePreparedBrepContact body, Point3d origin)
        {
            var patches = new List<Patch>();
            foreach (var face in body._faces)
                foreach (var hull in face.NaturalSurface.ReadContactPieces(face.Domain, origin, face.Plane?.Origin))
                    patches.Add(new(face, hull));
            return patches.ToArray();
        }

        private readonly record struct QueuedPair(Pair Value, double Lower);
    }

    private readonly record struct Pair(Patch First, Patch Second);
}
