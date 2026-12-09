using System.Buffers.Binary;
using System.Collections.Immutable;
using System.Security.Cryptography;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Identifies a native edge carrier whose imported bounded form is otherwise ambiguous.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<NativeEdgeCarrierKind>))]
public enum NativeEdgeCarrierKind
{
    /// <summary>A native line without an additional authored spline form.</summary>
    BareLine = 1,

    /// <summary>A native spline without an additional analytic label.</summary>
    Spline = 2,
}

/// <summary>Records the native carrier kind of a bounded affine edge form.</summary>
/// <param name="Kind">The kind supplied by the native geometry.</param>
/// <param name="FormFingerprint">The uppercase SHA-256 fingerprint binding the kind to the modeled points and interval.</param>
/// <remarks>An importer or converter may discard the provenance after an edit changes the bound form.</remarks>
public sealed record NativeEdgeCarrierRecord(NativeEdgeCarrierKind Kind, string FormFingerprint)
{
    /// <summary>Gets the native bare line's points at parameters zero and one when they reproduce the bound form exactly.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public SegmentRecord? BareLineBasis { get; init; }

    internal bool IsWellFormed => Kind is NativeEdgeCarrierKind.BareLine or NativeEdgeCarrierKind.Spline &&
        FormFingerprint is { Length: 64 } && FormFingerprint.All(char.IsAsciiHexDigitUpper) &&
        (BareLineBasis is not { } basis || Kind == NativeEdgeCarrierKind.BareLine && IsUsableBasis(basis));

    internal static NativeEdgeCarrierRecord? Capture(EdgeRecord edge, NativeEdgeCarrierKind kind, SegmentRecord? basis = null) =>
        Fingerprint(edge, kind) is { } fingerprint ? new(kind, fingerprint)
        {
            BareLineBasis = kind == NativeEdgeCarrierKind.BareLine ? FitBasis(edge, basis) : null,
        } : null;

    internal bool TryRead(EdgeRecord edge, out SegmentRecord? basis)
    {
        basis = null;
        if (!IsWellFormed || Fingerprint(edge, Kind) != FormFingerprint)
            return false;
        basis = FitBasis(edge, BareLineBasis);
        return true;
    }

    internal static Coordinate3 EvaluateBasis(SegmentRecord basis, double parameter) => new(
        Math.FusedMultiplyAdd(parameter, basis.End.X - basis.Start.X, basis.Start.X),
        Math.FusedMultiplyAdd(parameter, basis.End.Y - basis.Start.Y, basis.Start.Y),
        Math.FusedMultiplyAdd(parameter, basis.End.Z - basis.Start.Z, basis.Start.Z));

    private static bool IsUsableBasis(SegmentRecord basis) => basis.Start.IsFinite && basis.End.IsFinite && basis.Start != basis.End;

    private static SegmentRecord? FitBasis(EdgeRecord edge, SegmentRecord? basis) =>
        basis is not null && IsUsableBasis(basis) && edge.Curve is SplineCurveRecord { Controls: [var a, var b] } &&
        EvaluateBasis(basis, edge.Start) == a && EvaluateBasis(basis, edge.End) == b ? basis : null;

    private static string? Fingerprint(EdgeRecord edge, NativeEdgeCarrierKind kind)
    {
        if (edge.CurveLabel is not null)
            return null;
        (Coordinate3 A, Coordinate3 B, ImmutableArray<double> Knots, double Weight, int Representation)? shape = edge.Curve switch
        {
            SplineCurveRecord { Degree: 1, Controls: [var a, var b], Weights.IsDefaultOrEmpty: true } spline =>
                (a, b, spline.Knots, 1, 0),
            SplineCurveRecord { Degree: 1, Controls: [var a, var b], Weights: [var first, var last] } spline
                when first == last && double.IsFinite(first) && first > 0 => (a, b, spline.Knots, first, 1),
            HomogeneousSplineCurveRecord { Degree: 1, Controls: [var a, var b] } spline
                when a.Weight == b.Weight && double.IsFinite(a.Weight) && a.Weight != 0 =>
                (a.Numerator, b.Numerator, spline.Knots, a.Weight, 2),
            _ => null,
        };
        if (shape is not { } form || !form.A.IsFinite || !form.B.IsFinite || form.A == form.B ||
            form.Knots is not [var low, var firstKnot, var lastKnot, var high] ||
            !(double.IsFinite(low) && double.IsFinite(high) && low <= firstKnot && firstKnot < lastKnot && lastKnot <= high &&
                firstKnot <= edge.Start && edge.Start < edge.End && edge.End <= lastKnot && double.IsFinite(edge.End - edge.Start)))
            return null;
        if (kind == NativeEdgeCarrierKind.BareLine && (form.Representation != 0 || (edge.Start, edge.End) == (0d, 1d) ||
            low != firstKnot || lastKnot != high || firstKnot != edge.Start || lastKnot != edge.End))
            return null;

        Span<double> values = [form.A.X, form.A.Y, form.A.Z, form.B.X, form.B.Y, form.B.Z,
            low, firstKnot, lastKnot, high, edge.Start, edge.End, form.Weight, form.Representation];
        Span<byte> bytes = stackalloc byte[values.Length * sizeof(double)];
        for (var i = 0; i < values.Length; i++)
            BinaryPrimitives.WriteInt64LittleEndian(bytes[(i * sizeof(double))..],
                values[i] == 0 ? 0 : BitConverter.DoubleToInt64Bits(values[i]));
        return System.Convert.ToHexString(SHA256.HashData(bytes));
    }
}
