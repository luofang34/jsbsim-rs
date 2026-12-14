// SPDX-License-Identifier: LGPL-2.1-or-later
use super::*;
use crate::Error;
use crate::functions::{FunctionError, FunctionSet};
use crate::properties::PropertyTree;
use crate::xml::parse_document;

fn try_load_table(xml: &str) -> Result<Table, Error> {
    let mut tree = PropertyTree::new();
    for name in ["x", "y"] {
        tree.get_or_create(tree.root(), name).unwrap();
    }
    let doc = parse_document(xml.as_bytes(), "t.xml").unwrap();
    let el = doc.find_element("table").unwrap();
    let mut set = FunctionSet::new();
    let id = set.load_table(&mut tree, el, "")?;
    Ok(set.table(id).unwrap().clone())
}

#[test]
fn malformed_lookup_axis_numbers_are_rejected() {
    for lookup in [
        "axis1junk",
        "axis+1",
        "axis2",
        "axis4294967296",
        "axis4294967297",
        "axis999999999",
    ] {
        let xml = format!(
            "<dummy><table><independentVar lookup=\"{lookup}\">x</independentVar>\
             <tableData>0.0 1.0\n1.0 2.0\n</tableData></table></dummy>"
        );
        assert!(
            matches!(
                try_load_table(&xml),
                Err(Error::Function(FunctionError::Table { .. }))
            ),
            "{lookup}"
        );
    }
    assert!(
        try_load_table(
            "<dummy><table><independentVar lookup=\"axis1\">x</independentVar>\
             <tableData>0.0 1.0\n1.0 2.0\n</tableData></table></dummy>"
        )
        .is_ok()
    );
}

#[test]
fn lookup_axis_exceeding_independent_var_count_is_rejected() {
    let xml = "<dummy><table>\
        <independentVar lookup=\"axis1\">x</independentVar>\
        <independentVar lookup=\"axis3\">y</independentVar>\
        <tableData>0.0 1.0\n1.0 2.0\n</tableData>\
        </table></dummy>";
    let err = try_load_table(xml).unwrap_err();
    let message = err.to_string();
    assert!(message.contains("axis 3"), "{message}");
    assert!(message.contains("2 <independentVar>"), "{message}");
}
