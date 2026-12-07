// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/form_fill/regularity.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Conservative geometric operations for form fill surfaces.</summary>
public static class FormFillOperations
{
    /// <summary>Checks the open patches and directed knot seams of a portable positive-weight tensor chart.</summary>
    /// <inheritdoc cref="FormFill.CertifyRegularity" path="/param|/returns|/remarks|/exception"/>
    public static bool CertifyRegularity(HomogeneousSplineSurfaceRecord surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!surface.Controls.IsDefault && surface.Controls.Length > BSplineSurface.FillProofControlLimit)
            throw new ArithmeticException("The cap exceeds the regularity proof control limit.");
        return FormFill.CertifyRegularity(SurfaceConverter.ReadHomogeneousSpline(surface));
    }
}
