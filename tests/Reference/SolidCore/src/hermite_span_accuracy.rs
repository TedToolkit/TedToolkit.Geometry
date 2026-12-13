// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::curve::curve::p1::test_span_accuracy as span_accuracy;
use std::error::Error;

mod hermite_span_accuracy_fixture;

fn main() -> Result<(), Box<dyn Error>> {
    hermite_span_accuracy_fixture::run()
}
