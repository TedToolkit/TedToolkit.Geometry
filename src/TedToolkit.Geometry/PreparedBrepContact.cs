using Interval = TedToolkit.Geometry.RoundedInterval;
using Hull = TedToolkit.Geometry.BSplineSurface.ContactHull;

namespace TedToolkit.Geometry;

/// <summary>Reusable geometry for boundary distance and material contact queries against a B-rep snapshot.</summary>
public sealed partial class PreparedBrepContact
{
    private const int PairLimit = 1 << 16;
    private const int WitnessProjections = 6;
    private readonly Brep _body;
    private readonly Face[] _faces;
    private readonly Bounds3d _bounds;
    private readonly NativePreparedBrepContact? _native;

    internal PreparedBrepContact(Brep body)
    {
        if (body.Faces.IsEmpty)
            throw new InvalidOperationException("A body contact query requires at least one face in each snapshot.");
        _body = body;
        if (body.HasNativeSynthesizedUvTrimProvenance())
        {
            _native = new(body);
            _faces = [];
            return;
        }
        _faces = new Face[body.Faces.Length];
        var bounds = Bounds3d.Empty;
        for (var i = 0; i < _faces.Length; i++)
        {
            var entity = body.Faces[i];
            _faces[i] = new(body, new(i), entity);
            foreach (var control in entity.Surface.ControlPoints)
                bounds = bounds.Include(control);
        }
        _bounds = bounds;
    }

    /// <inheritdoc cref="Brep.GetBoundaryDistance"/>
    public BrepBoundaryDistance GetBoundaryDistance(Brep other, double accuracy = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(accuracy > 0 && double.IsFinite(accuracy)))
            throw new ArgumentOutOfRangeException(nameof(accuracy));
        var cylinderPair = Brep.HasNativeCoaxialCylinderContactPair(_body, other);
        if (ReadNativePreparation(other, cylinderPair) is { } native)
            return native.GetBoundaryDistance(other, accuracy, cylinderPair);
        return new BracketSearch(this, new(other)).Run(d => d.MeetsWidth(accuracy), double.PositiveInfinity);
    }

    /// <inheritdoc cref="Brep.ClassifyContact"/>
    public BrepContactResult ClassifyContact(Brep other, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var cylinderPair = Brep.HasNativeCoaxialCylinderContactPair(_body, other);
        if (ReadNativePreparation(other, cylinderPair) is { } native)
            return native.ClassifyContact(other, tolerance);
        var second = new PreparedBrepContact(other);
        var search = new BracketSearch(this, second);
        var distance = search.Run(d => d.UpperBound <= tolerance || d.LowerBound > tolerance, tolerance);
        if (distance.UpperBound <= tolerance)
            return new(BrepContactKind.Meets, distance);
        if (distance.LowerBound <= tolerance)
            return new(BrepContactKind.Undetermined, distance);

        var firstInSecond = FindMaterialContainment(_body, search.FirstPatches, other, distance.LowerBound);
        var secondInFirst = FindMaterialContainment(other, search.SecondPatches, _body, distance.LowerBound);
        var kind = firstInSecond == true || secondInFirst == true ? BrepContactKind.Meets :
            firstInSecond == false && secondInFirst == false ? BrepContactKind.Separated : BrepContactKind.Undetermined;
        return new(kind, distance);
    }

    // A prepared marked operand retains its trim availability when queried again.
    // An authored operand can be prepared in the native order when paired with it.
    private NativePreparedBrepContact? ReadNativePreparation(Brep other, bool cylinderPair) => _native ??
        (cylinderPair || other.HasNativeSynthesizedUvTrimProvenance() ? new NativePreparedBrepContact(_body) : null);

    private sealed class Face
    {
        private readonly CertifiedFaceTrims? _trims;
        private readonly bool _coversRectangle;

        internal Face(Brep body, BrepFaceId id, BrepFace entity)
        {
            Id = id;
            Surface = entity.Surface;
            Plane = entity.Plane;
            _trims = CertifiedFaceTrims.TryCreate(body, entity);
            Domain = Surface.ActiveSurfaceBounds;
            if (_trims is { } trims && trims.OuterBounds.TryIntersect(Domain, out var trimmed))
                Domain = trimmed;
            _coversRectangle = entity.Loops.IsEmpty || _trims?.CoversRectangle(Domain) == true;
        }

        internal BrepFaceId Id { get; }
        internal BSplineSurface Surface { get; }
        internal PlanarSurface3d? Plane { get; }
        internal Bounds2d Domain { get; }

        internal bool? Classify(Bounds2d rectangle) => _coversRectangle ? true : _trims?.Classify(rectangle);

        internal Bounds2d? FindBoundaryPoint(Point2d target, Bounds2d window) =>
            _trims?.FindBoundaryPoint(target, window, Surface.ActiveSurfaceBounds);
    }

    private sealed record Patch(Face Face, Hull Hull, bool Inside)
    {
        internal Bounds2d Domain => Hull.Domain;
        internal bool Contains(Point2d point) => Domain.Contains(point) && (Inside || Face.Classify(new(point)) == true);

        internal BoundarySample? Sample()
        {
            foreach (var sample in Samples())
                if (Contains(sample))
                    return ReadSample(new(sample));
            return SampleBoundary(Domain.Midpoint);
        }

        internal BrepBoundaryPoint Evaluate(Point2d uv) => new(Face.Id, uv, Face.Surface.Evaluate(uv.X, uv.Y));

        internal BoundarySample ReadSample(Bounds2d parameters) => new(Evaluate(parameters.Midpoint), parameters);

        internal BoundarySample? SampleBoundary(Point2d target) =>
            !Inside && Face.FindBoundaryPoint(target, Domain) is { } region ? ReadSample(region) : null;

        internal Patch? WithHull(Hull child)
        {
            var inside = Inside ? true : Face.Classify(child.Domain);
            return inside == false ? null : new(Face, child, inside == true);
        }

        private IEnumerable<Point2d> Samples()
        {
            yield return Domain.Midpoint;
            if (!Inside)
            {
                yield return new(Domain.U.Evaluate(.25), Domain.V.Evaluate(.25));
                yield return new(Domain.U.Evaluate(.75), Domain.V.Evaluate(.25));
                yield return new(Domain.U.Evaluate(.25), Domain.V.Evaluate(.75));
                yield return new(Domain.U.Evaluate(.75), Domain.V.Evaluate(.75));
            }
            yield return Domain.Min;
            yield return new(Domain.Max.X, Domain.Min.Y);
            yield return Domain.Max;
            yield return new(Domain.Min.X, Domain.Max.Y);
        }
    }

    private sealed partial class BracketSearch
    {
        private readonly double _scale;
        private readonly PriorityQueue<Pair, (double Lower, int Order)> _queue = new();
        private int _pairsMade;
        private double _upper = double.PositiveInfinity;
        private BrepBoundaryWitness? _witness;

        internal BracketSearch(PreparedBrepContact first, PreparedBrepContact second)
        {
            var bounds = first._bounds.Union(second._bounds);
            var origin = bounds.Midpoint;
            var scale = Math.Max(bounds.Min.OffsetFrom(origin).MaximumMagnitude, bounds.Max.OffsetFrom(origin).MaximumMagnitude);
            if (!double.IsFinite(scale))
                throw new ArithmeticException("The common boundary distance frame is not finite.");
            _scale = scale > 0 ? scale : 1;
            FirstPatches = CreatePatches(first, origin, _scale);
            SecondPatches = CreatePatches(second, origin, _scale);
            foreach (var a in FirstPatches)
            foreach (var b in SecondPatches)
                Enqueue(new(a, b), 0);
        }

        internal Patch[] FirstPatches { get; }
        internal Patch[] SecondPatches { get; }

        internal BrepBoundaryDistance Run(Func<BrepBoundaryDistance, bool> stop, double seed)
        {
            var initial = _queue.UnorderedItems.OrderBy(item => item.Priority);
            foreach (var (pair, priority) in initial)
            {
                if (priority.Lower > seed || priority.Lower >= _upper)
                    break;
                ImproveWitness(pair);
                if (stop(ReadDistance(0)) && _queue.TryPeek(out _, out var nearest))
                    return ReadDistance(nearest.Lower);
            }

            while (_queue.TryDequeue(out var pair, out var priority))
            {
                var lower = priority.Lower;
                if (stop(ReadDistance(lower)) || _pairsMade >= PairLimit)
                    return ReadDistance(lower);
                var axis = pair.Direction;
                if (!pair.HasDirection)
                {
                    var direction = ImproveWitness(pair);
                    if (stop(ReadDistance(lower)))
                        return ReadDistance(lower);
                    if (!direction.TryNormalizeDirection(out axis))
                        pair.Second.Hull.Center.Subtract(pair.First.Hull.Center).TryNormalizeDirection(out axis);
                    var improved = ReadPairLower(pair, lower, axis);
                    if (improved > lower)
                    {
                        if (improved < _upper)
                            _queue.Enqueue(pair with { Direction = axis, HasDirection = true }, (improved, priority.Order));
                        continue;
                    }
                }
                var (splitFirst, alongU, canSplit) = ChooseSplit(pair, axis);
                if (!canSplit)
                    return ReadDistance(lower);
                var patch = splitFirst ? pair.First : pair.Second;
                var (left, right) = patch.Hull.Split(alongU);
                EnqueueChild(left);
                EnqueueChild(right);

                void EnqueueChild(Hull hull)
                {
                    if (patch.WithHull(hull) is { } child)
                        Enqueue(splitFirst ? new(child, pair.Second) : new(pair.First, child), lower, axis);
                }
            }
            return _witness.HasValue ? ReadDistance(_upper) :
                throw new ArithmeticException("The body contact search has no retained face pairs.");
        }

        private static (bool First, bool AlongU, bool CanSplit) ChooseSplit(Pair pair, Vector3d axis)
        {
            var a = ReadVariation(pair.First, axis);
            var b = ReadVariation(pair.Second, axis);
            var splitFirst = (!b.CanSplit || a.Rank >= b.Rank) && a.CanSplit;
            return splitFirst ? (true, a.AlongU, true) : (false, b.AlongU, b.CanSplit);

            static (bool AlongU, bool CanSplit, double Rank) ReadVariation(Patch patch, Vector3d axis)
            {
                var hull = patch.Hull;
                var (u, v) = hull.EstimateAxisVariation(axis);
                if (!patch.Inside || Math.Max(u, v) < 1e-6 * hull.Size)
                {
                    var x = hull.EstimateAxisVariation(new(1, 0, 0));
                    var y = hull.EstimateAxisVariation(new(0, 1, 0));
                    var z = hull.EstimateAxisVariation(new(0, 0, 1));
                    // A trim can exclude a cell only when it is small in the two chart directions.
                    var weight = patch.Inside ? 1 : .5;
                    u = Math.Max(u, weight * Math.Max(x.U, Math.Max(y.U, z.U)));
                    v = Math.Max(v, weight * Math.Max(x.V, Math.Max(y.V, z.V)));
                }
                var canSplitU = hull.CanSplit(true);
                var canSplitV = hull.CanSplit(false);
                var alongU = canSplitU && (!canSplitV || u >= v);
                return (alongU, canSplitU || canSplitV, alongU ? u : v);
            }
        }

        private void Enqueue(Pair pair, double parentLower, Vector3d localAxis = default)
        {
            var lower = ReadPairLower(pair, parentLower, localAxis);
            if (lower < _upper)
                _queue.Enqueue(pair, (lower, _pairsMade++));
        }

        private double ReadPairLower(Pair pair, double parentLower, Vector3d localAxis)
        {
            var a = pair.First.Hull;
            var b = pair.Second.Hull;
            var (ax, ay, az) = a.Box;
            var (bx, by, bz) = b.Box;
            var lower = BSplineSurface.ReadDistanceLength((Gap(ax, bx), Gap(ay, by), Gap(az, bz))).Low;
            lower = Along(lower, b.Center.Subtract(a.Center));
            lower = Along(lower, localAxis);
            if (_witness is { } witness)
                lower = Along(lower, witness.Second.Point.OffsetFrom(witness.First.Point));
            return Math.Max(parentLower, ((Interval)lower * _scale).Low);

            double Along(double bound, Vector3d direction)
            {
                if (!direction.TryNormalizeDirection(out var axis))
                    return bound;
                var gap = Gap(a.Project(axis), b.Project(axis));
                if (gap <= bound)
                    return bound;
                return Math.Max(bound, ((Interval)gap / BSplineSurface.ReadDistanceLength((axis.X, axis.Y, axis.Z))).Low);
            }
        }

        private BrepBoundaryDistance ReadDistance(double lower) => new(Math.Min(lower, _upper), _upper, _witness);

        private static double Gap(Interval first, Interval second) => Math.Max(0,
            Math.Max(((Interval)first.Low - second.High).Low, ((Interval)second.Low - first.High).Low));

        private static Patch[] CreatePatches(PreparedBrepContact body, Point3d origin, double scale)
        {
            var patches = new List<Patch>();
            foreach (var face in body._faces)
                foreach (var hull in face.Surface.ReadContactHulls(face.Domain, origin, scale))
                {
                    var inside = face.Classify(hull.Domain);
                    if (inside != false)
                        patches.Add(new(face, hull, inside == true));
                }
            return patches.ToArray();
        }
    }

    private readonly record struct BoundarySample(BrepBoundaryPoint Witness, Bounds2d ParameterEnclosure)
    {
        internal Point2d Parameters => Witness.Parameters;
        internal Point3d Point => Witness.Point;
    }

    private readonly record struct Pair(Patch First, Patch Second, Vector3d Direction = default, bool HasDirection = false);
}
