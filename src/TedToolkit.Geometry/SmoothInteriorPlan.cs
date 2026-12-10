// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts frozen G2 crossing preparation in blend/fillet_section/smooth_interior_plan.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Represents a detached G² preparation for an endpoint-only partition or one isolated contact crossing.</summary>
public sealed class SmoothInteriorPlan
{
    private readonly SmoothInteriorStationSections? _sections;

    private SmoothInteriorPlan() { }

    private SmoothInteriorPlan(Interval station, double maximumHalfWidth, SmoothInteriorStationSections sections)
    {
        Station = new(station.Low, station.High);
        MaximumHalfWidth = maximumHalfWidth;
        _sections = sections;
    }

    /// <summary>Gets the isolated crossing interval on the local contact branch, or null for endpoint-only input.</summary>
    public ParameterInterval? Station { get; }

    /// <summary>Gets the lower bound for half the distance to the nearer neighboring partition endpoint.</summary>
    /// <value>Zero for endpoint-only input.</value>
    public double MaximumHalfWidth { get; }

    /// <summary>Prepares an endpoint-only partition or certifies one isolated C² crossing on an affine leader.</summary>
    /// <param name="definition">A G2 rolling-ball round with order two.</param>
    /// <param name="partition">The increasing endpoint parameters and, optionally, one approximate crossing between them in the leader domain.</param>
    /// <param name="plan">The immutable local plan on success, otherwise null.</param>
    /// <returns>Whether the supplied partition and, when present, both rails at the isolated crossing satisfy the numerical G² preparation conditions.</returns>
    /// <remarks>
    /// Supply the complete original partition. The crossing proof follows one local contact pair selected by the
    /// definition's seeds. The returned plan contains the station bracket, inward width and sided derivative jump bounds.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="definition"/> is null.</exception>
    public static bool TryPrepare(HighOrderRoundSurface3d definition, ReadOnlySpan<double> partition,
        [NotNullWhen(true)] out SmoothInteriorPlan? plan)
    {
        plan = null;
        if (!TryPrepareIsolatedStation(definition, partition, out var isolated) || !isolated.HasCompatibleRails())
            return false;
        plan = isolated;
        return true;
    }

    // Preserve the isolated station evidence if the same-crossing rail intervals are too broad.
    internal static bool TryPrepareIsolatedStation(HighOrderRoundSurface3d definition, ReadOnlySpan<double> partition,
        [NotNullWhen(true)] out SmoothInteriorPlan? plan)
    {
        ArgumentNullException.ThrowIfNull(definition);
        plan = null;
        if (definition.Order != 2 || partition.Length is < 2 or > 3 ||
            !(partition[0] >= definition.Domain.U.Min && partition[^1] <= definition.Domain.U.Max))
            return false;
        for (var i = 0; i < partition.Length; i++)
            if (!double.IsFinite(partition[i]) || i > 0 && partition[i - 1] >= partition[i])
                return false;

        if (partition.Length == 2)
        {
            plan = new();
            return true;
        }

        try
        {
            if (!ExactRoundBuilder.TryPrepareSmoothInteriorSections(definition, partition[0], partition[1], partition[2],
                    out var station, out var sections))
                return false;

            var left = ((Interval)station.Low - partition[0]).Low;
            var right = ((Interval)partition[2] - station.High).Low;
            var halfWidth = (((Interval)Math.Min(left, right)) * .5).Low;
            if (!(halfWidth > 0 && double.IsFinite(halfWidth)))
                return false;
            plan = new(station, halfWidth, sections);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Represents componentwise jump bounds in model-space coordinates for one station derivative.</summary>
    /// <param name="Value">Bounds on the derivative after the station minus the derivative before it.</param>
    /// <param name="HeightDerivative">Bounds on the first derivative of the jump in normalized section height.</param>
    /// <param name="HeightSecondDerivative">Bounds on the second derivative of the jump in normalized section height.</param>
    public readonly record struct JumpBounds(Bounds3d Value, Bounds3d HeightDerivative, Bounds3d HeightSecondDerivative);

    /// <summary>Gets componentwise enclosures of both station derivative jumps at a section height.</summary>
    /// <param name="height">The normalized height from the first rail at zero to the second rail at one.</param>
    /// <param name="first">Bounds on the first station derivative jump and its section derivatives on success.</param>
    /// <param name="second">Bounds on the second station derivative jump and its section derivatives on success.</param>
    /// <returns>Whether the plan contains an isolated station and both jump rows were bounded at the supplied height.</returns>
    public bool TryReadJump(double height, out JumpBounds first, out JumpBounds second)
    {
        first = second = default;
        if (!TryReadJumpEnclosure(height, out var jump))
            return false;
        first = ReadBounds(jump.First);
        second = ReadBounds(jump.Second);
        return true;

        static JumpBounds ReadBounds(SmoothInteriorSectionRow row) =>
            new(ToBox(row.Value), ToBox(row.HeightDerivative), ToBox(row.HeightSecondDerivative));

        static Bounds3d ToBox(RoundedVector3d vector) =>
            new(Lower(vector.X.Low), Lower(vector.Y.Low), Lower(vector.Z.Low),
                Upper(vector.X.High), Upper(vector.Y.High), Upper(vector.Z.High));

        // Bounds3d reserves these finite encodings for infinity. Widen an endpoint
        // that happens to use one of them by one representable value.
        static double Lower(double value) => ParameterInterval.IsUnbounded(value) ? Math.BitDecrement(value) : value;
        static double Upper(double value) => ParameterInterval.IsUnbounded(value) ? Math.BitIncrement(value) : value;
    }

    internal bool TryReadJumpEnclosure(double height, out SmoothInteriorJumpJet jump)
    {
        jump = default;
        return _sections is not null && _sections.TryRead(height, out _, out _, out jump);
    }

    internal bool HasCompatibleRails() =>
        _sections is null || CheckRailAt(_sections, 0) && CheckRailAt(_sections, 1);

    private static bool CheckRailAt(SmoothInteriorStationSections sections, double height) =>
        sections.TryRead(height, out var left, out var right, out _) && CheckRail(left, right, sections.HasCommonSection);

    internal static bool CheckRail(SmoothInteriorSectionJet left, SmoothInteriorSectionJet right) =>
        CheckRail(left, right, hasCommonSection: false);

    private static bool CheckRail(SmoothInteriorSectionJet left, SmoothInteriorSectionJet right, bool hasCommonSection)
    {
        if (!IsFinite(left) || !IsFinite(right))
            return false;
        var difference = hasCommonSection ? default : right.Section - left.Section;
        var firstJump = hasCommonSection ? default : right.StationFirst - left.StationFirst;
        var secondJump = hasCommonSection ? default : right.StationSecond - left.StationSecond;
        // The largest component lower bound gives a lower bound on the pointwise native scale.
        var scale = Math.Max(1, Math.Max(ScaleLower(left), ScaleLower(right)));
        var tolerance = ((Interval)scale).TightMultiply(Math.ScaleB(1, -43)).Low;
        return CheckNorm(difference.Value) && CheckNorm(difference.HeightDerivative) &&
            CheckNorm(difference.HeightSecondDerivative) && CheckNorm(firstJump.Value) &&
            CheckNormal(left) && CheckNormal(right);

        bool CheckNorm(RoundedVector3d vector)
        {
            var norm = vector.ScaledLength();
            return norm.IsFinite && norm.High <= tolerance;
        }

        bool CheckNormal(SmoothInteriorSectionJet jet)
        {
            var cross = jet.StationFirst.Value.Cross(jet.Section.HeightDerivative);
            var length = cross.ScaledLength();
            if (!length.IsFinite || !(length.Low > 0))
                return false;
            // Compare the unnormalized projection to tolerance * length. Both bounds
            // use the same crossing enclosure, including the lower bound on length.
            var limit = ((Interval)tolerance).TightMultiply(length.Low).Low;
            return ProjectionBounded(cross.Dot(firstJump.HeightDerivative), limit) &&
                ProjectionBounded(cross.Dot(secondJump.Value), limit);
        }

        static bool ProjectionBounded(Interval dot, double limit) => dot.IsFinite && dot.Magnitude <= limit;
        static bool IsFinite(SmoothInteriorSectionJet jet) => jet.Section.IsFinite && jet.StationFirst.IsFinite && jet.StationSecond.IsFinite;
        static double ScaleLower(SmoothInteriorSectionJet jet) => Math.Max(RowLower(jet.Section),
            Math.Max(RowLower(jet.StationFirst), RowLower(jet.StationSecond)));
        static double RowLower(SmoothInteriorSectionRow row) => Math.Max(VectorLower(row.Value),
            Math.Max(VectorLower(row.HeightDerivative), VectorLower(row.HeightSecondDerivative)));
        static double VectorLower(RoundedVector3d vector) => Math.Max(AbsLower(vector.X),
            Math.Max(AbsLower(vector.Y), AbsLower(vector.Z)));
        static double AbsLower(Interval value) => Math.Max(0, Math.Max(value.Low, -value.High));
    }
}

public static partial class ExactRoundBuilder
{
    internal static bool TryPrepareSmoothInteriorSections(HighOrderRoundSurface3d definition, double previous,
        double nominal, double next, out Interval station, [NotNullWhen(true)] out SmoothInteriorStationSections? sections)
    {
        station = default;
        sections = null;
        if (definition.Leader is not LineSegment3d guide)
            return false;
        var origin = guide.Evaluate(nominal);
        var chord = new RoundedVector3d(guide.End) - new RoundedVector3d(guide.Start);
        var start = new RoundedVector3d(guide.Start) - new RoundedVector3d(origin);
        Span<Vector2d> rates = stackalloc Vector2d[2];
        if (!origin.IsFinite || !chord.IsFinite || !(chord.ScaledLength().Low > 0) ||
            !TryFindCertificateContacts(definition, nominal, SplineKnotSide.Left, out var first, out var second, rates) ||
            !TryReadSmoothInteriorKnot(definition, first, second, rates, SplineKnotSide.Left, out var beforePin))
            return false;

        var increasing = beforePin.Side == SplineKnotSide.Left;
        var afterPin = beforePin with { Side = increasing ? SplineKnotSide.Right : SplineKnotSide.Left };
        var axis = (beforePin.OnFirst ? 0 : 2) + (beforePin.AlongU ? 0 : 1);
        var margin = Math.ScaleB(Math.Max(1, Math.Abs(nominal)), -43);
        var bracket = Interval.Outward(nominal - margin, nominal + margin);
        if (!(previous < bracket.Low && bracket.High < next) || ReadProof(null) is not { } ordinary)
            return false;

        ReadOnlySpan<Interval> guess = [first.X, first.Y, second.X, second.Y];
        Span<Interval> commonTube = stackalloc Interval[4], root = stackalloc Interval[4], tube = stackalloc Interval[4];
        var motion = ReadMotion(bracket);
        if (!ordinary.TryEnclose(motion, guess, [], commonTube, root, out var inverse) ||
            !ContainsOnlySmoothInteriorKnot(definition.First.Surface, commonTube[0], commonTube[1], true, beforePin) ||
            !ContainsOnlySmoothInteriorKnot(definition.Second.Surface, commonTube[2], commonTube[3], false, beforePin) ||
            !ordinary.TryReadStationRate(motion, root, inverse, axis, out var rate) ||
            !(increasing ? rate.Low > 0 : rate.High < 0))
            return false;

        var knot = beforePin.Knot;
        if (!ordinary.TryEnclose(ReadMotion(bracket.Low), guess, [], tube, root, out _, commonTube) ||
            !StrictSide(root[axis], knot, beforePin.Side) ||
            !ordinary.TryEnclose(ReadMotion(bracket.High), guess, [], tube, root, out _, commonTube) ||
            !StrictSide(root[axis], knot, afterPin.Side) ||
            !ordinary.TryEnclose(ReadMotion(nominal), guess, [], tube, root, out _, commonTube))
            return false;

        // The root curve stays in the common tube and crosses strictly once. The
        // mean-value bound tightens the crossing enclosure before taking sided jets.
        var image = nominal + ((Interval)knot - root[axis]) / rate;
        station = new(Math.Max(bracket.Low, image.Low), Math.Min(bracket.High, image.High));
        if (!station.IsFinite || station.Low > station.High)
            return false;
        var stationMotion = ReadMotion(station);
        var basis = definition.Thumbweight is { } weight ? new HighOrderSectionBasis(2, weight) : null;
        var equalArea = basis is null ? new EqualAreaRoundWeight(2) : null;
        const int controlCount = 3 * 2 + 2;
        var before = new HomogeneousTaylorControl[controlCount];
        if (!ReadSide(beforePin, stationMotion, guess, commonTube, tube, root, before))
            return false;
        var beforeControls = ImmutableArray.CreateRange(before);
        var crossingSupport = beforePin.OnFirst ? definition.First : definition.Second;
        if (beforePin.Knot == .5 && crossingSupport.Surface is BSplineSurface spline &&
            HasIdenticalCubicKnotSides(spline, beforePin.AlongU))
        {
            // The support continuations use one polynomial and the regular contact
            // system has one local solution, so both station sections are the same.
            sections = new(origin, beforeControls, origin, beforeControls, hasCommonSection: true);
            return true;
        }

        var after = new HomogeneousTaylorControl[controlCount];
        if (!ReadSide(afterPin, stationMotion, guess, commonTube, tube, root, after))
            return false;
        sections = new(origin, beforeControls, origin, ImmutableArray.CreateRange(after));
        return true;

        bool ReadSide(SupportKnotSide pin, BlendStationProof.Motion range, ReadOnlySpan<Interval> point,
            ReadOnlySpan<Interval> common, Span<Interval> box, Span<Interval> result, Span<HomogeneousTaylorControl> controls)
        {
            if (ReadProof(pin) is not { } proof ||
                !proof.TryEnclose(range, point, [], box, result, out var verified, common) ||
                !(result[axis].Low <= knot && knot <= result[axis].High))
                return false;
            // Both continued sides agree in the contact equations on the C² knot.
            // At the certified crossing the knot coordinate is exact.
            result[axis] = knot;
            if (!proof.TryReadHighOrderSection(range, result, verified, 2, 2, basis, equalArea, controls, pointJet: true))
                return false;
            // Nonnegative Bernstein basis functions sum to one on the entire section.
            foreach (var control in controls)
                if (!(control.Weight[0].Low > 0 && control.Weight[0].IsFinite))
                    return false;
            return true;
        }

        BlendStationProof.Motion ReadMotion(Interval argument)
        {
            var position = start + chord * argument;
            // A nonzero constant scaling of the plane normal preserves the plane equation.
            return new(new(Taylor(position.X, chord.X), Taylor(position.Y, chord.Y), Taylor(position.Z, chord.Z)),
                new((IntervalTaylor)chord.X, (IntervalTaylor)chord.Y, (IntervalTaylor)chord.Z),
                (Interval)Math.Abs(definition.First.SignedOffset), (Interval)Math.Abs(definition.Second.SignedOffset));
        }

        BlendStationProof? ReadProof(SupportKnotSide? pin)
        {
            var a = ReadPatch(definition.First, first, pin is { OnFirst: true } ? pin : null);
            var b = ReadPatch(definition.Second, second, pin is { OnFirst: false } ? pin : null);
            return a is null || b is null ? null :
                new(a, b, Math.Sign(definition.First.SignedOffset), Math.Sign(definition.Second.SignedOffset), varying: false);
        }

        BlendSupportPatch? ReadPatch(RollingBallSupport support, Point2d contact, SupportKnotSide? pin) =>
            BlendSupportPatch.CreateForDefinition(support, contact, origin, 0,
                pin is { AlongU: true } ? pin : null, pin is { AlongU: false } ? pin : null);

        static IntervalTaylor Taylor(Interval value, Interval rate)
        {
            IntervalTaylor result = value;
            result[1] = rate;
            return result;
        }

        static bool StrictSide(Interval root, double knot, SplineKnotSide side) =>
            side == SplineKnotSide.Left ? root.High < knot : root.Low > knot;
    }

    internal static bool HasIdenticalCubicKnotSides(BSplineSurface surface, bool alongU)
    {
        if (!surface.Weights.IsEmpty || (alongU ? surface.DegreeU : surface.DegreeV) != 3 ||
            !(alongU ? surface.KnotsU : surface.KnotsV).SequenceEqual([0, 0, 0, 0, .5, 1, 1, 1, 1]))
            return false;

        var countV = surface.ControlPointCountV;
        var count = alongU ? countV : surface.ControlPointCountU;
        var stride = alongU ? countV : 1;
        var controls = surface.ControlPoints;
        for (var i = 0; i < count; i++)
        {
            var start = alongU ? i : i * countV;
            var a = controls[start];
            var b = controls[start + stride];
            var c = controls[start + 2 * stride];
            var d = controls[start + 3 * stride];
            var e = controls[start + 4 * stride];
            if (!EqualThird(a.X, b.X, c.X, d.X, e.X) || !EqualThird(a.Y, b.Y, c.Y, d.Y, e.Y) ||
                !EqualThird(a.Z, b.Z, c.Z, d.Z, e.Z))
                return false;
        }
        return true;

        static bool EqualThird(double a, double b, double c, double d, double e)
        {
            // The knot ensures C². For these equal half spans the difference
            // of their third derivatives is 48 * (a - 2b + 2c - 2d + e).
            var ends = FloatingPointExpansion.Add([a], [e]);
            var middle = FloatingPointExpansion.Subtract(FloatingPointExpansion.Subtract([c], [b]), [d]);
            return FloatingPointExpansion.IsZero(FloatingPointExpansion.Add(FloatingPointExpansion.Add(ends, middle), middle));
        }
    }
}
