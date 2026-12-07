// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the authored STEP spline types in solidcore-record/src/step/geom.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>A STEP LOGICAL, where an unknown value is distinct from false.</summary>
public enum StepLogical { Unknown, False, True }

/// <summary>The authored STEP B-spline curve form.</summary>
public enum StepSplineCurveForm { Unspecified, PolylineForm, CircularArc, EllipticArc, ParabolicArc, HyperbolicArc }

/// <summary>The authored STEP B-spline surface form.</summary>
public enum StepSplineSurfaceForm
{
    Unspecified,
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Revolution,
    Ruled,
    GeneralizedCone,
    Quadric,
    LinearExtrusion,
}

/// <summary>The declared or implied arrangement of a STEP spline's knots.</summary>
public enum StepKnotSpecification { Unspecified, Uniform, QuasiUniform, PiecewiseBezier }

/// <summary>A STEP knot vector before expansion for a kernel evaluator.</summary>
/// <param name="Values">The strictly increasing knot values.</param>
/// <param name="Multiplicities">The positive repetition count per distinct knot.</param>
public readonly record struct StepKnotVector(ImmutableArray<double> Values, ImmutableArray<int> Multiplicities);

/// <summary>The authored STEP B-spline curve and its knot vector.</summary>
/// <param name="Degree">The polynomial degree.</param>
/// <param name="ControlPoints">The control points in model or parameter units.</param>
/// <param name="Weights">Positive rational weights in control order, or an empty array for a polynomial curve.</param>
/// <param name="Knots">The distinct knots and their multiplicities.</param>
/// <param name="KnotSpecification">The knot arrangement.</param>
/// <param name="Form">The curve form.</param>
/// <param name="Closed">The authored closed-curve flag.</param>
/// <param name="SelfIntersecting">The authored self-intersection flag.</param>
public sealed record StepSplineCurveRecord(int Degree, ImmutableArray<Coordinate3> ControlPoints,
    ImmutableArray<double> Weights, StepKnotVector Knots, StepKnotSpecification KnotSpecification,
    StepSplineCurveForm Form, StepLogical Closed, StepLogical SelfIntersecting);

/// <summary>The authored STEP tensor-product surface with its control net in U-major order.</summary>
/// <param name="DegreeU">The polynomial degree in U.</param>
/// <param name="DegreeV">The polynomial degree in V.</param>
/// <param name="CountU">The number of rows in the control net.</param>
/// <param name="CountV">The number of controls per row.</param>
/// <param name="ControlPoints">Controls in millimeters, indexed by <c>u * CountV + v</c>.</param>
/// <param name="Weights">Positive rational weights in control order, or an empty array for a polynomial surface.</param>
/// <param name="KnotsU">Distinct U knots and multiplicities.</param>
/// <param name="KnotsV">Distinct V knots and multiplicities.</param>
/// <param name="KnotSpecification">The knot arrangement.</param>
/// <param name="Form">The surface form.</param>
/// <param name="ClosedU">The authored U closure flag.</param>
/// <param name="ClosedV">The authored V closure flag.</param>
/// <param name="SelfIntersecting">The authored self-intersection flag.</param>
public sealed record StepSplineSurfaceRecord(int DegreeU, int DegreeV, int CountU, int CountV,
    ImmutableArray<Coordinate3> ControlPoints, ImmutableArray<double> Weights, StepKnotVector KnotsU, StepKnotVector KnotsV,
    StepKnotSpecification KnotSpecification, StepSplineSurfaceForm Form, StepLogical ClosedU, StepLogical ClosedV,
    StepLogical SelfIntersecting);
