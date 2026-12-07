// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the triple of Bernstein fields in SolidCore's offset/construction/bernstein.rs.

namespace TedToolkit.Geometry;

/// <summary>A vector field whose three components are Bernstein polynomials on the unit parameter square.</summary>
public sealed class BernsteinSurfaceVector
{
    /// <summary>Creates a field with independent component degrees.</summary>
    public BernsteinSurfaceVector(BernsteinSurfacePolynomial x, BernsteinSurfacePolynomial y, BernsteinSurfacePolynomial z)
    {
        ArgumentNullException.ThrowIfNull(x);
        ArgumentNullException.ThrowIfNull(y);
        ArgumentNullException.ThrowIfNull(z);
        (X, Y, Z) = (x, y, z);
    }

    /// <summary>The X component.</summary>
    public BernsteinSurfacePolynomial X { get; }

    /// <summary>The Y component.</summary>
    public BernsteinSurfacePolynomial Y { get; }

    /// <summary>The Z component.</summary>
    public BernsteinSurfacePolynomial Z { get; }

    /// <summary>Evaluates all three components at U and V in the unit interval.</summary>
    public Vector3d Evaluate(double u, double v) => new(X.Evaluate(u, v), Y.Evaluate(u, v), Z.Evaluate(u, v));

    /// <summary>Forms the scalar dot product field.</summary>
    public BernsteinSurfacePolynomial Dot(BernsteinSurfaceVector other)
    {
        ArgumentNullException.ThrowIfNull(other);
        return X.Multiply(other.X).Add(Y.Multiply(other.Y)).Add(Z.Multiply(other.Z));
    }

    /// <summary>Forms the vector cross product field.</summary>
    public BernsteinSurfaceVector Cross(BernsteinSurfaceVector other)
    {
        ArgumentNullException.ThrowIfNull(other);
        return new(Y.Multiply(other.Z).Subtract(Z.Multiply(other.Y)),
            Z.Multiply(other.X).Subtract(X.Multiply(other.Z)),
            X.Multiply(other.Y).Subtract(Y.Multiply(other.X)));
    }

    /// <summary>Subtracts another vector field component by component.</summary>
    public BernsteinSurfaceVector Subtract(BernsteinSurfaceVector other)
    {
        ArgumentNullException.ThrowIfNull(other);
        return new(X.Subtract(other.X), Y.Subtract(other.Y), Z.Subtract(other.Z));
    }

    /// <summary>Multiplies each component by the supplied scalar field.</summary>
    public BernsteinSurfaceVector Multiply(BernsteinSurfacePolynomial scalar)
    {
        ArgumentNullException.ThrowIfNull(scalar);
        return new(X.Multiply(scalar), Y.Multiply(scalar), Z.Multiply(scalar));
    }

    /// <summary>Forms the first partial derivative along the specified parameter axis.</summary>
    public BernsteinSurfaceVector Differentiate(SurfaceParameterAxis axis) =>
        new(X.Differentiate(axis), Y.Differentiate(axis), Z.Differentiate(axis));

    /// <summary>Remaps a subrectangle of the unit square to the whole unit square.</summary>
    public BernsteinSurfaceVector Restrict(ParameterInterval u, ParameterInterval v) =>
        new(X.Restrict(u, v), Y.Restrict(u, v), Z.Restrict(u, v));
}
