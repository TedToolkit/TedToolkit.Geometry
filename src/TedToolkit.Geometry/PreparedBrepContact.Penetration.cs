// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
namespace TedToolkit.Geometry;

public sealed partial class PreparedBrepContact
{
    /// <inheritdoc cref="Brep.GetPenetrationDepth"/>
    public BrepPenetrationDepth? GetPenetrationDepth(Brep other, double tolerance, CancellationToken cancellationToken = default) =>
        _body.GetPenetrationDepth(other, tolerance, cancellationToken);
}
