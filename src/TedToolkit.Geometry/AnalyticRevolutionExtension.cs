// Adapts rot_turn, generator_is_circle, and extend_as_itself in SolidCore's surface/offset_surface.rs.

namespace TedToolkit.Geometry;

internal sealed partial record AnalyticRevolutionExtension(Frame3d Frame, SurfaceParameterAxis RotationAxis, double Angle,
    AnalyticRevolutionExtension.CircularGenerator? Generator)
{
    private const int MaxSpans = 4096;
    private const double QuarterTurn = Math.PI / 2;
    internal bool AlongU => RotationAxis == SurfaceParameterAxis.U;

    internal (ParameterInterval Interval, bool Wrap)? ContactLimit(Bounds2d source, bool alongU)
    {
        var interval = alongU ? source.U : source.V;
        if (alongU == AlongU)
            return (ClosedTurn(interval).Domain, true);
        if (Generator is not { LimitContactToTurn: true, Angle: > 0 and < Math.Tau } circle)
            return null;
        var halfGap = .5 * (Math.Tau - circle.Angle) * (interval.Length / circle.Angle);
        return (new(interval.Min - halfGap, interval.Max + halfGap), false);
    }

    internal (ParameterInterval Domain, double Angle, double Span, int Count) ClosedTurn(ParameterInterval source)
    {
        var gap = Math.PI - .5 * Angle;
        var count = (int)Math.Ceiling(gap / QuarterTurn);
        var angle = count == 0 ? QuarterTurn : gap / count;
        var span = source.Length / Angle * angle;
        return (new(source.Min - count * span, source.Max + count * span), angle, span, count);
    }

    internal BSplineSurface Extend(BSplineSurface source, Bounds2d target, bool closeTurn)
    {
        var rotationKnots = (AlongU ? source.KnotsU : source.KnotsV).ToArray().ToList();
        var generatorKnots = (AlongU ? source.KnotsV : source.KnotsU).ToArray().ToList();
        var rotationDegree = AlongU ? source.DegreeU : source.DegreeV;
        var generatorDegree = AlongU ? source.DegreeV : source.DegreeU;
        if (rotationDegree != 2 || generatorDegree != (Generator is null ? 1 : 2))
            throw new NotSupportedException("Analytic continuation requires a quadratic rotation and a line or quadratic circular generator.");

        var net = new List<List<Control>>();
        var rotationCount = AlongU ? source.ControlPointCountU : source.ControlPointCountV;
        var generatorCount = AlongU ? source.ControlPointCountV : source.ControlPointCountU;
        for (var r = 0; r < rotationCount; r++)
        {
            var row = new List<Control>(generatorCount);
            for (var g = 0; g < generatorCount; g++)
                row.Add(ReadControl(source, AlongU, r, g));
            net.Add(row);
        }

        var alongGenerator = AlongU ? target.V : target.U;
        var generatorSpan = Generator is { } circle ? (generatorKnots[^1] - generatorKnots[0]) / circle.Angle * QuarterTurn : 0;
        ExtendGenerator(net, generatorKnots, alongGenerator.Min, generatorSpan, high: false);
        ExtendGenerator(net, generatorKnots, alongGenerator.Max, generatorSpan, high: true);
        var turn = ClosedTurn(new(rotationKnots[0], rotationKnots[^1]));
        var alongRotation = AlongU ? target.U : target.V;
        ExtendRotation(net, rotationKnots, alongRotation.Min, turn.Angle, turn.Span, closeTurn ? turn.Count : null, high: false);
        ExtendRotation(net, rotationKnots, alongRotation.Max, turn.Angle, turn.Span, closeTurn ? turn.Count : null, high: true);

        var uCount = AlongU ? net.Count : net[0].Count;
        var vCount = AlongU ? net[0].Count : net.Count;
        var points = new Point3d[checked(uCount * vCount)];
        var weights = new double[points.Length];
        for (var u = 0; u < uCount; u++)
        for (var v = 0; v < vCount; v++)
        {
            var control = AlongU ? net[u][v] : net[v][u];
            if (!control.Point.IsFinite || !(control.Weight > 0 && double.IsFinite(control.Weight)))
                throw new ArithmeticException("An analytic extension control exceeds the finite spline range.");
            points[u * vCount + v] = control.Point;
            weights[u * vCount + v] = control.Weight;
        }
        return new(source.DegreeU, source.DegreeV, points, (AlongU ? rotationKnots : generatorKnots).ToArray(),
            (AlongU ? generatorKnots : rotationKnots).ToArray(), weights);
    }

    private void ExtendGenerator(List<List<Control>> net, List<double> knots, double goal, double originalSpan, bool high)
    {
        var from = high ? knots[^1] : knots[0];
        var sign = high ? 1 : -1;
        if ((goal - from) * sign <= 0)
            return;
        var end = high ? net[0].Count - 1 : 0;
        var inner = end - sign;
        if (Generator is not { } circle)
        {
            var last = high ? from - knots[^3] : knots[2] - from;
            var fraction = (goal - from) * sign / last;
            foreach (var row in net)
            {
                var a = row[end];
                var b = row[inner];
                var weight = a.Weight + (a.Weight - b.Weight) * fraction;
                var wa = a.Point.OffsetFrom(default).Scale(a.Weight);
                var wb = b.Point.OffsetFrom(default).Scale(b.Weight);
                if (!(weight > 0 && double.IsFinite(weight)))
                    throw new ArithmeticException("A continued linear generator has an invalid weight.");
                var point = wa.Add(wa.Subtract(wb).Scale(fraction)).Divide(weight).AsPoint();
                Insert(row, [new(point, weight)], high);
            }
            Join(knots, [goal], 1, high);
            return;
        }

        // The spacing of the generator spans is based on its original
        // chart, even after the other end has been continued.
        var extraKnots = MakeKnots(from, goal, originalSpan, null, high);
        var first = net[0][end];
        var center = circle.Center;
        if (circle.MajorRadius > 0)
            center = Frame.Origin.Along(Unit(Radial(first.Point)), circle.MajorRadius);
        var axis = Unit(first.Point.OffsetFrom(center).Cross(first.Point.OffsetFrom(net[0][inner].Point)));
        var added = Arcs(first, center, axis, extraKnots.Length, QuarterTurn);
        var reference = FurthestFromAxis(net[0]);
        var ray = Radial(net[0][reference].Point);
        var length = ray.Length;
        var baseWeight = net[0][reference].Weight;
        var axisDirection = Frame.ZAxis;
        for (var i = 1; i < net.Count; i++)
        {
            var control = net[i][reference];
            var radial = Radial(control.Point);
            var scale = radial.Length / length;
            var angle = Math.Atan2(ray.Cross(radial).Dot(axisDirection), ray.Dot(radial));
            var relativeWeight = control.Weight / baseWeight;
            var column = new Control[added.Length];
            for (var a = 0; a < added.Length; a++)
            {
                var sample = added[a];
                var radius = Radial(sample.Point);
                var foot = sample.Point.Along(radius, -1);
                column[a] = new(foot.Along(Turn(radius, axisDirection, angle), scale), sample.Weight * relativeWeight);
            }
            Insert(net[i], column, high);
        }
        Insert(net[0], added, high);
        Join(knots, extraKnots, 2, high);
    }

    private void ExtendRotation(List<List<Control>> net, List<double> knots, double goal, double angle, double span,
        int? count, bool high)
    {
        var from = high ? knots[^1] : knots[0];
        var extraKnots = MakeKnots(from, goal, span, count, high);
        if (extraKnots.Length == 0)
            return;
        var row = high ? net[^1] : net[0];
        var inner = high ? net[^2] : net[1];
        var reference = FurthestFromAxis(row);
        var axis = Frame.ZAxis;
        var p = row[reference].Point;
        var orientation = p.OffsetFrom(Frame.Origin).Cross(p.OffsetFrom(inner[reference].Point)).Dot(axis);
        if (!(Math.Abs(orientation) > 0 && double.IsFinite(orientation)))
            throw new ArithmeticException("The outgoing direction around the axis cannot be determined.");
        var extra = new List<Control>[extraKnots.Length * 2];
        for (var i = 0; i < extra.Length; i++)
            extra[i] = new(row.Count);
        foreach (var control in row)
        {
            var arc = Arcs(control, Frame.Origin, axis.Scale(Math.Sign(orientation)), extraKnots.Length, angle);
            for (var i = 0; i < arc.Length; i++)
                extra[i].Add(arc[i]);
        }
        Insert(net, extra, high);
        Join(knots, extraKnots, 2, high);
    }

    private Vector3d Radial(Point3d point)
    {
        var relative = point.OffsetFrom(Frame.Origin);
        var axis = Frame.ZAxis;
        return relative.Subtract(axis.Scale(relative.Dot(axis)));
    }

    private int FurthestFromAxis(List<Control> controls)
    {
        var index = 0;
        var distance = 0d;
        for (var i = 0; i < controls.Count; i++)
        {
            var radius = Radial(controls[i].Point).Length;
            if (radius > distance)
                (index, distance) = (i, radius);
        }
        return distance > 0 ? index : throw new ArithmeticException("The generating controls lie on the revolution axis.");
    }

    private static Control[] Arcs(Control start, Point3d center, Vector3d axis, int count, double angle)
    {
        var cosine = Math.Cos(.5 * angle);
        var relative = start.Point.OffsetFrom(center);
        var foot = center.Along(axis, relative.Dot(axis));
        var radial = start.Point.OffsetFrom(foot);
        var result = new Control[count * 2];
        for (var i = 0; i < count; i++)
        {
            result[2 * i] = new(foot.Along(Turn(radial, axis, (i + .5) * angle), 1 / cosine), start.Weight * cosine);
            result[2 * i + 1] = new(foot.Along(Turn(radial, axis, (i + 1) * angle), 1), start.Weight);
        }
        return result;
    }

    private static Vector3d Turn(Vector3d relative, Vector3d axis, double angle)
    {
        var (sine, cosine) = Math.SinCos(angle);
        return relative.Scale(cosine).Add(axis.Cross(relative).Scale(sine)).Add(axis.Scale(relative.Dot(axis) * (1 - cosine)));
    }

    private static Vector3d Unit(Vector3d value) => value.TryNormalizeDirection(out var unit) ? unit :
        throw new ArithmeticException("The analytic extension has a degenerate circle or axis.");

    private static double[] MakeKnots(double from, double goal, double span, int? fixedCount, bool high)
    {
        var direction = high ? 1 : -1;
        if ((goal - from) * direction <= 0)
            return [];
        var count = fixedCount ?? Math.Ceiling((goal - from) * direction / span);
        if (!(span > 0 && count > 0 && count <= MaxSpans))
            throw new ArithmeticException("The analytic extension needs more spans than can be represented.");
        var result = new double[(int)count];
        var previous = from;
        for (var i = 0; i < result.Length; i++)
        {
            result[i] = from + direction * ((i + 1) * span);
            if (!double.IsFinite(result[i]) || !((result[i] - previous) * direction > 0))
                throw new ArithmeticException("An analytic extension knot cannot be represented.");
            previous = result[i];
        }
        return result;
    }

    private static void Join(List<double> knots, double[] added, int degree, bool high)
    {
        if (added.Length == 0)
            return;
        var prefix = new List<double>(added.Length * degree + 1);
        for (var i = 0; i < added.Length; i++)
        {
            var duplicates = i == added.Length - 1 ? degree + 1 : degree;
            for (var j = 0; j < duplicates; j++)
                prefix.Add(added[i]);
        }
        knots.RemoveAt(high ? knots.Count - 1 : 0);
        Insert(knots, prefix, high);
    }

    private static void Insert<T>(List<T> original, IEnumerable<T> outward, bool high)
    {
        if (high)
            original.AddRange(outward);
        else
            original.InsertRange(0, outward.Reverse());
    }

    private static Control ReadControl(BSplineSurface surface, bool alongU, int rotation, int generator)
    {
        var i = alongU ? rotation * surface.ControlPointCountV + generator : generator * surface.ControlPointCountV + rotation;
        return new(surface.ControlPoints[i], surface.Weights.IsEmpty ? 1 : surface.Weights[i]);
    }

    internal static CircularGenerator? ReadCircularGenerator(BSplineSurface surface, SurfaceParameterAxis rotation)
    {
        return ReadCircularPath(surface, rotation == SurfaceParameterAxis.V, 0) is { } path
            ? new(path.Center, path.Angle, 0) : null;
    }

    private static CircularPath? ReadCircularPath(BSplineSurface surface, bool alongU, int fixedIndex)
    {
        var knots = alongU ? surface.KnotsU : surface.KnotsV;
        var count = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
        if ((alongU ? surface.DegreeU : surface.DegreeV) != 2 || (count & 1) == 0 ||
            !IsClamped(knots, 2))
            return null;
        for (var i = 3; i < knots.Length - 3; i += 2)
            if (knots[i - 1] >= knots[i] || knots[i] != knots[i + 1])
                return null;

        var center = default(Point3d);
        var axis = default(Vector3d);
        var radius = 0d;
        var angle = 0d;
        for (var i = 0; i + 2 < count; i += 2)
        {
            var start = ReadControl(surface, alongU, i, fixedIndex);
            var mid = ReadControl(surface, alongU, i + 1, fixedIndex);
            var end = ReadControl(surface, alongU, i + 2, fixedIndex);
            var a = mid.Point.OffsetFrom(start.Point);
            var b = end.Point.OffsetFrom(mid.Point);
            var la = a.Length;
            var lb = b.Length;
            var scale = Math.Max(start.Point.MaximumMagnitude, Math.Max(mid.Point.MaximumMagnitude, end.Point.MaximumMagnitude));
            var tolerance = 1e-10 * Math.Max(la, lb) + 7.105427357601002e-15 * scale;
            var cosine = mid.Weight / Math.Sqrt(start.Weight) / Math.Sqrt(end.Weight);
            if (!(la > tolerance && Math.Abs(la - lb) <= tolerance && cosine > 0 && cosine < 1) ||
                !a.TryNormalizeDirection(out var ta) || !b.TryNormalizeDirection(out var tb))
                return null;
            var cross = ta.Cross(tb);
            var half = .5 * Math.Atan2(cross.Length, ta.Dot(tb));
            if (!(half > 0 && Math.Abs(Math.Cos(half) - cosine) <= 1e-9))
                return null;
            if (!cross.TryNormalizeDirection(out var normal))
                return null;
            var r = la / Math.Tan(half);
            var c = start.Point.Along(normal.Cross(ta), r);
            if (!c.IsFinite || !(r > 0 && double.IsFinite(r)))
                return null;
            if (i == 0)
                (center, radius, axis) = (c, r, normal);
            else if (c.OffsetFrom(center).Length > 1e-9 * radius + tolerance ||
                Math.Abs(r - radius) > 1e-9 * radius + tolerance || axis.Dot(normal) < 1 - 1e-10)
                return null;
            angle += 2 * half;
        }
        if (!(angle is > 0 and <= Math.Tau + 1e-9))
            return null;
        var first = ReadControl(surface, alongU, 0, fixedIndex).Point;
        var last = ReadControl(surface, alongU, count - 1, fixedIndex).Point;
        if (angle > Math.Tau || Math.Tau - angle < 1e-9 && last.OffsetFrom(first).Length <= 1e-12 * radius)
            angle = Math.Tau;
        return new(center, axis, angle, radius);
    }

    private static bool IsClamped(ReadOnlySpan<double> knots, int degree) =>
        knots[0] == knots[degree] && knots[^1] == knots[^(degree + 1)];

    private readonly record struct Control(Point3d Point, double Weight);
    private readonly record struct CircularPath(Point3d Center, Vector3d Axis, double Angle, double Radius);
    internal readonly record struct CircularGenerator(Point3d Center, double Angle, double MajorRadius, bool LimitContactToTurn = true);
}
