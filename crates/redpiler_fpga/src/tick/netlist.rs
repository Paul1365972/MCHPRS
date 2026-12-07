use anyhow::{ensure, Context};
use serde::Deserialize;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs::File;
use std::io::BufReader;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize)]
#[serde(untagged)]
pub enum Bit {
    Wire(u32),
    Constant(char),
}

#[derive(Deserialize)]
pub struct Module {
    pub ports: BTreeMap<String, Port>,
    pub cells: BTreeMap<String, Cell>,
    netnames: BTreeMap<String, Net>,
}

#[derive(Deserialize)]
pub struct Port {
    pub direction: Direction,
    pub bits: Vec<Bit>,
}

#[derive(Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Direction {
    Input,
    Output,
}

#[derive(Deserialize)]
pub struct Cell {
    #[serde(rename = "type")]
    pub kind: String,
    pub connections: BTreeMap<String, Vec<Bit>>,
    pub port_directions: BTreeMap<String, Direction>,
}

#[derive(Deserialize)]
struct Net {
    bits: Vec<Bit>,
    attributes: Attributes,
}

#[derive(Deserialize)]
struct Attributes {
    init: Option<String>,
    within_tick: Option<String>,
}

impl Module {
    pub fn read(directory: &Path, name: &str) -> anyhow::Result<Self> {
        #[derive(Deserialize)]
        struct Design {
            modules: HashMap<String, Module>,
        }
        let path = directory.join(format!("{name}.json"));
        let mut design: Design = serde_json::from_reader(BufReader::new(File::open(&path)?))
            .with_context(|| format!("reading {}", path.display()))?;
        design
            .modules
            .remove(name)
            .with_context(|| format!("missing module {name}"))
    }

    pub fn bits(&self, name: &str, direction: Direction) -> anyhow::Result<&[Bit]> {
        let port = self
            .ports
            .get(name)
            .with_context(|| format!("missing port {name}"))?;
        ensure!(
            port.direction == direction,
            "port {name} must be {direction:?}"
        );
        ensure!(!port.bits.is_empty(), "port {name} has no bits");
        Ok(&port.bits)
    }

    pub fn initial(&self) -> anyhow::Result<HashMap<Bit, char>> {
        let mut initial = HashMap::new();
        for net in self.netnames.values() {
            let Some(digits) = &net.attributes.init else {
                continue;
            };
            ensure!(
                digits.len() == net.bits.len(),
                "wrong width for initializer {digits}"
            );
            for (&bit, digit) in net.bits.iter().zip(digits.chars().rev()) {
                if digit == 'x' {
                    continue;
                }
                ensure!(
                    matches!(digit, '0' | '1'),
                    "invalid initializer digit {digit}"
                );
                ensure!(
                    initial.insert(bit, digit).is_none_or(|old| old == digit),
                    "conflicting initial values for {bit:?}"
                );
            }
        }
        Ok(initial)
    }

    pub fn within_tick(&self) -> HashSet<Bit> {
        self.netnames
            .values()
            .filter(|net| {
                net.attributes
                    .within_tick
                    .as_ref()
                    .is_some_and(|v| v.contains('1'))
            })
            .flat_map(|net| net.bits.iter().copied())
            .collect()
    }
}

pub fn range(width: usize) -> String {
    if width == 1 {
        String::new()
    } else {
        format!("[{}:0] ", width - 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn register_aliases_must_agree_on_known_initial_bits() {
        let module = |alias| -> Module {
            serde_json::from_value(json!({
                "ports": {}, "cells": {},
                "netnames": {
                    "first": { "bits": [2, 3], "attributes": { "init": "x1" } },
                    "second": { "bits": [2, 3], "attributes": { "init": alias } }
                }
            }))
            .unwrap()
        };
        let initial = module("0x").initial().unwrap();
        assert_eq!(initial[&Bit::Wire(2)], '1');
        assert_eq!(initial[&Bit::Wire(3)], '0');
        assert!(module("00").initial().is_err());
    }
}
