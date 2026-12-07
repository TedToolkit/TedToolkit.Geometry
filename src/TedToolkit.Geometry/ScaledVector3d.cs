namespace TedToolkit.Geometry;

internal readonly record struct ScaledVector3d(ScaledNumber X, ScaledNumber Y, ScaledNumber Z)
{
    public bool IsZero => X.IsZero && Y.IsZero && Z.IsZero;

    public ScaledNumber Length => Dot(this).SquareRoot();

    public static ScaledVector3d From(Vector3d value) =>
        new(ScaledNumber.From(value.X), ScaledNumber.From(value.Y), ScaledNumber.From(value.Z));

    public ScaledNumber Dot(ScaledVector3d other) =>
        X.Multiply(other.X).Add(Y.Multiply(other.Y)).Add(Z.Multiply(other.Z));

    public ScaledVector3d Add(ScaledVector3d other) =>
        new(X.Add(other.X), Y.Add(other.Y), Z.Add(other.Z));

    public ScaledVector3d Subtract(ScaledVector3d other) =>
        new(X.Subtract(other.X), Y.Subtract(other.Y), Z.Subtract(other.Z));

    public ScaledVector3d Scale(ScaledNumber factor) =>
        new(X.Multiply(factor), Y.Multiply(factor), Z.Multiply(factor));

    public ScaledVector3d Cross(ScaledVector3d other) => new(
        ScaledNumber.DifferenceOfProducts(Y, other.Z, Z, other.Y),
        ScaledNumber.DifferenceOfProducts(Z, other.X, X, other.Z),
        ScaledNumber.DifferenceOfProducts(X, other.Y, Y, other.X));

    public Vector3d ToVector() => new(X.ToDouble(), Y.ToDouble(), Z.ToDouble());

    public Vector3d Unit(ScaledNumber length) =>
        new(X.Divide(length).ToDouble(), Y.Divide(length).ToDouble(), Z.Divide(length).ToDouble());
}
