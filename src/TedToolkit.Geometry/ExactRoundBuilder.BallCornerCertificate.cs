// Adapts BallImplicit, ball_certified_root, and geom/krawczyk.rs from SolidCore. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryFindCertifiedBallCenter(ReadOnlySpan<RevolvedSupport> geometry,
        ReadOnlySpan<RollingBallSupport> supports, Point3d hint, double ballRadius, out Point3d center)
    {
        center = default;
        var magnitude = ballRadius;
        foreach (var support in geometry)
            magnitude = Math.Max(magnitude, Math.Max(support.Radius, hint.OffsetFrom(support.Origin).MaximumMagnitude));
        if (!double.IsFinite(magnitude))
            return false;
        var scale = Math.ScaleB(1, Math.ILogB(magnitude));

        Span<BallCornerEquation> equations = stackalloc BallCornerEquation[3];
        for (var i = 0; i < equations.Length; i++)
            equations[i] = BallCornerEquation.About(geometry[i], supports[i].SignedOffset, hint, scale);

        // Work about the hint in scaled coordinates. The proof box has half-width
        // 1e-12 of that length scale, independent of translation and model units.
        const double halfWidth = 1e-12;
        var position = default(Vector3d);
        Span<Vector3d> inverse = stackalloc Vector3d[3];
        for (var i = 0; i < 50; i++)
        {
            if (!TryInvertBallJacobian(equations, position, inverse))
                return false;
            var value = new Vector3d(equations[0].Evaluate(position), equations[1].Evaluate(position), equations[2].Evaluate(position));
            var step = new Vector3d(inverse[0].Dot(value), inverse[1].Dot(value), inverse[2].Dot(value));
            position = position.Subtract(step);
            if (i > 0 && step.MaximumMagnitude <= halfWidth * .01)
                break;
        }
        if (!TryInvertBallJacobian(equations, position, inverse) || !ProvesBallCenter(equations, position, inverse, halfWidth))
            return false;
        center = hint.Along(position, scale);
        return center.IsFinite;
    }

    private static bool TryInvertBallJacobian(ReadOnlySpan<BallCornerEquation> equations, Vector3d at, Span<Vector3d> inverse)
    {
        var a = equations[0].Gradient(at);
        var b = equations[1].Gradient(at);
        var c = equations[2].Gradient(at);
        var x = b.Cross(c);
        var y = c.Cross(a);
        var z = a.Cross(b);
        var determinant = a.Dot(x);
        var scale = Math.Max(a.MaximumMagnitude, Math.Max(b.MaximumMagnitude, c.MaximumMagnitude));
        if (!(Math.Abs(determinant) > 1e-6 * scale * scale * scale) || !double.IsFinite(determinant))
            return false;
        inverse[0] = new Vector3d(x.X, y.X, z.X).Divide(determinant);
        inverse[1] = new Vector3d(x.Y, y.Y, z.Y).Divide(determinant);
        inverse[2] = new Vector3d(x.Z, y.Z, z.Z).Divide(determinant);
        return true;
    }

    private static bool ProvesBallCenter(ReadOnlySpan<BallCornerEquation> equations, Vector3d at,
        ReadOnlySpan<Vector3d> inverse, double halfWidth)
    {
        ReadOnlySpan<double> center = [at.X, at.Y, at.Z];
        ReadOnlySpan<RoundedInterval> point = [at.X, at.Y, at.Z];
        ReadOnlySpan<RoundedInterval> box =
        [
            RoundedInterval.Outward(at.X - halfWidth, at.X + halfWidth),
            RoundedInterval.Outward(at.Y - halfWidth, at.Y + halfWidth),
            RoundedInterval.Outward(at.Z - halfWidth, at.Z + halfWidth),
        ];
        Span<RoundedInterval> values = stackalloc RoundedInterval[3];
        Span<RoundedInterval> jacobian = stackalloc RoundedInterval[9];
        for (var i = 0; i < 3; i++)
        {
            values[i] = equations[i].EncloseValue(point);
            equations[i].EncloseGradient(box, jacobian.Slice(3 * i, 3));
        }

        ReadOnlySpan<double> inverseRows = [inverse[0].X, inverse[0].Y, inverse[0].Z,
            inverse[1].X, inverse[1].Y, inverse[1].Z, inverse[2].X, inverse[2].Y, inverse[2].Z];
        Span<RoundedInterval> contraction = stackalloc RoundedInterval[9];
        if (!(KrawczykRootSolver.GetContraction(inverseRows, jacobian, 3, contraction) < 1))
            return false;
        Span<RoundedInterval> image = stackalloc RoundedInterval[3];
        KrawczykRootSolver.ComputeImage(center, inverseRows, values, contraction, box, image);
        return KrawczykRootSolver.IsStrictlyInside(image, box);
    }

    // The rows of A and the coefficients b and c in xᵀ A x + 2 bᵀ x + c.
    private readonly record struct BallCornerEquation(Vector3d RowX, Vector3d RowY, Vector3d RowZ, Vector3d B, double C)
    {
        public static BallCornerEquation About(RevolvedSupport support, double offset, Point3d hint, double scale)
        {
            var d = hint.OffsetFrom(support.Origin).Divide(scale);
            var scaledOffset = offset / scale;
            var axis = support.Axis;
            if (support.Kind == BlendSupportKind.Plane)
                return new(default, default, default, axis.Scale(.5), axis.Dot(d) - scaledOffset);

            var radius = support.Radius / scale;
            var (sin, cos) = support.Kind == BlendSupportKind.Cone ? Math.SinCos(support.Additional) : (0d, 1d);
            var square = cos * cos;
            var axisTerm = support.Kind == BlendSupportKind.Sphere ? default : axis;
            var x = new Vector3d(square, 0, 0).Subtract(axisTerm.Scale(axisTerm.X));
            var y = new Vector3d(0, square, 0).Subtract(axisTerm.Scale(axisTerm.Y));
            var z = new Vector3d(0, 0, square).Subtract(axisTerm.Scale(axisTerm.Z));
            var ad = new Vector3d(x.Dot(d), y.Dot(d), z.Dot(d));
            var section = cos * radius + scaledOffset;
            var slope = section * sin;
            return new(x, y, z, ad.Subtract(axisTerm.Scale(slope)),
                d.Dot(ad) - 2 * slope * axisTerm.Dot(d) - section * section);
        }

        private Vector3d Apply(Vector3d at) => new(RowX.Dot(at), RowY.Dot(at), RowZ.Dot(at));

        public double Evaluate(Vector3d at) => at.Dot(Apply(at).Add(B.Scale(2))) + C;

        public Vector3d Gradient(Vector3d at) => Apply(at).Add(B).Scale(2);

        public RoundedInterval EncloseValue(ReadOnlySpan<RoundedInterval> at) => C +
            at[0] * (Dot(RowX, at) + 2 * B.X) + at[1] * (Dot(RowY, at) + 2 * B.Y) + at[2] * (Dot(RowZ, at) + 2 * B.Z);

        public void EncloseGradient(ReadOnlySpan<RoundedInterval> at, Span<RoundedInterval> result)
        {
            result[0] = 2 * (Dot(RowX, at) + B.X);
            result[1] = 2 * (Dot(RowY, at) + B.Y);
            result[2] = 2 * (Dot(RowZ, at) + B.Z);
        }

        private static RoundedInterval Dot(Vector3d coefficients, ReadOnlySpan<RoundedInterval> at) =>
            coefficients.X * at[0] + coefficients.Y * at[1] + coefficients.Z * at[2];
    }
}
