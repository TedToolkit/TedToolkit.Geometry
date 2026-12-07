// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts parameter, projection and oriented evaluation in SolidCore's surface/volume/p1.rs.

namespace TedToolkit.Geometry;

/// <summary>An analytic volume map from local parameters to oriented model space.</summary>
public abstract partial class VolumeMap3d
{
    // A complete jet of total order three contains nineteen partials besides the position.
    internal const int MaximumOrder = 3;
    internal const int MaximumPartials = 19;
    private protected const double EffectiveZero = 1e-12;

    private protected VolumeMap3d(Frame3d frame)
    {
        if (!frame.Origin.IsFinite || !frame.IsValid())
            throw new ArgumentException("The volume map requires a finite orthonormal frame.", nameof(frame));
        Frame = frame;
    }

    /// <summary>Gets the model-space origin and axes of the map.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the natural parameter box before orientation.</summary>
    public abstract Bounds3d ParameterDomain { get; }

    /// <summary>Checks whether a point belongs to the parameter domain of every stage.</summary>
    /// <param name="parameters">The position in the local coordinates of this map.</param>
    /// <returns>True if the finite input and its intermediate images are admissible for their stages.</returns>
    /// <exception cref="ArithmeticException">An intermediate image or its local coordinates exceed the finite range.</exception>
    public virtual bool ContainsParameters(Point3d parameters) => parameters.IsFinite;

    /// <summary>Checks whether a model-space point belongs to the input domain of the map.</summary>
    /// <param name="point">The input position in model space.</param>
    /// <returns>True if the finite position is admissible after conversion to local parameters.</returns>
    /// <exception cref="ArithmeticException">The parameter conversion or an intermediate image exceeds the finite range.</exception>
    public bool ContainsModelPoint(Point3d point) => point.IsFinite && ContainsParameters(ReadProjectionPoint(point));

    /// <summary>Evaluates local volume parameters and applies the output frame.</summary>
    /// <param name="parameters">The three finite coordinates in parameter space.</param>
    /// <returns>The mapped position in model space.</returns>
    /// <exception cref="ArgumentException">A coordinate is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The position exceeds the finite range.</exception>
    public Point3d Evaluate(Point3d parameters) => EvaluateDerivatives(parameters, 0, []);

    /// <summary>Maps a model-space position by converting it into the frame before evaluation.</summary>
    /// <param name="point">The finite position in model space.</param>
    /// <returns>The deformed position in model space.</returns>
    /// <exception cref="ArgumentException">The position is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The parameter conversion or deformed position exceeds the finite range.</exception>
    public Point3d Map(Point3d point) => Evaluate(ReadProjectionPoint(point));

    /// <summary>Evaluates the model-space position and first partials along the three parameter axes.</summary>
    /// <param name="parameters">The three finite coordinates in parameter space.</param>
    /// <returns>The position and the unnormalized partials in U, V, W order.</returns>
    /// <exception cref="ArgumentException">A coordinate is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The position or a derivative is nonfinite or undefined.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV, Vector3d DerivativeW) EvaluateWithDerivatives(
        Point3d parameters)
    {
        Span<Vector3d> first = stackalloc Vector3d[3];
        var point = EvaluateDerivatives(parameters, 1, first);
        return (point, first[2], first[1], first[0]);
    }

    /// <summary>Evaluates the model-space position and Cartesian partials through a total order.</summary>
    /// <param name="parameters">The three finite coordinates in parameter space.</param>
    /// <param name="maxTotalOrder">The maximum sum of differentiation orders, from zero through three.</param>
    /// <param name="derivatives">The packed destination in U-major order with W varying fastest and the position omitted.
    /// For total order two the order is W, WW, V, VW, VV, U, UW, UV, UU.</param>
    /// <returns>The model-space position. Extra destination entries are left untouched.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The requested order is unsupported.</exception>
    /// <exception cref="ArgumentException">A coordinate is nonfinite or the destination is too short.</exception>
    /// <exception cref="ArithmeticException">The position or a derivative is nonfinite or undefined.</exception>
    public Point3d EvaluateDerivatives(Point3d parameters, int maxTotalOrder, Span<Vector3d> derivatives)
    {
        if (!parameters.IsFinite)
            throw new ArgumentException("The parameters must be finite.", nameof(parameters));
        var count = ValidateDerivativeRequest(maxTotalOrder, derivatives);
        Span<Vector3d> scratch = stackalloc Vector3d[MaximumPartials];
        var partials = scratch[..count];
        partials.Clear();
        var point = EvaluateOriented(parameters, maxTotalOrder, partials);
        if (!point.IsFinite)
            throw new ArithmeticException("The volume position exceeds the finite range.");
        CopyFinitePartials(partials, derivatives);
        return point;
    }

    /// <summary>Finds local parameter guesses for an oriented model-space position.</summary>
    /// <param name="point">The finite model-space position to invert.</param>
    /// <returns>The inverse candidates, including alternate parameters at a periodic seam when applicable.</returns>
    /// <exception cref="ArgumentException">The position is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A parameter guess exceeds the finite range.</exception>
    public abstract Point3d[] GetInverseParameterGuesses(Point3d point);

    private protected abstract Point3d EvaluateOriented(Point3d parameters, int order, Span<Vector3d> partials);

    private protected Point3d OrientEvaluation(Point3d position, Span<Vector3d> partials)
    {
        for (var i = 0; i < partials.Length; i++)
            partials[i] = Frame.ToWorld(partials[i]);
        return Frame.ToWorld(position);
    }

    internal Point3d ReadProjectionPoint(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The position must be finite.", nameof(point));
        var local = Frame.ToLocal(point);
        return local.IsFinite ? local : throw new ArithmeticException("The volume frame coordinates exceed the finite range.");
    }

    private static int ValidateDerivativeRequest(int maxTotalOrder, Span<Vector3d> derivatives)
    {
        if ((uint)maxTotalOrder > MaximumOrder)
            throw new ArgumentOutOfRangeException(nameof(maxTotalOrder));
        var count = (maxTotalOrder + 1) * (maxTotalOrder + 2) * (maxTotalOrder + 3) / 6 - 1;
        if (derivatives.Length < count)
            throw new ArgumentException("The destination does not hold all requested partials.", nameof(derivatives));
        return count;
    }

    internal static void CopyFinitePartials(ReadOnlySpan<Vector3d> partials, Span<Vector3d> destination)
    {
        foreach (var partial in partials)
            if (!partial.IsFinite)
                throw new ArithmeticException("A requested partial derivative exceeds the finite range.");
        partials.CopyTo(destination);
    }

    internal static int PartialIndex(int order, int u, int v, int w)
    {
        var index = -1;
        for (var i = 0; i < u; i++)
            index += (order - i + 1) * (order - i + 2) / 2;
        for (var j = 0; j < v; j++)
            index += order - u - j + 1;
        return index + w;
    }
}
