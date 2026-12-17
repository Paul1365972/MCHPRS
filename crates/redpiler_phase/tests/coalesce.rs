mod common;

use common::{graph, node_named};
use mchprs_redpiler::graph::Graph;
use mchprs_redpiler::passes::Pass;
use mchprs_redpiler_phase::coalesce::Coalesce;

fn merged(mut graph: Graph) -> Vec<String> {
    Coalesce.run(&mut graph);
    let nodes = graph.node_indices().map(|node| &graph[node].names);
    let merged = nodes.filter(|names| names.len() > 1);
    merged.map(|names| names.join(" ")).collect()
}

#[test]
fn duplicates_merge_across_two_stages() {
    let merged = merged(graph(
        "circuit @two_stages {
           %lever = lever -> [%torch1:0, %torch2:0]
           %torch1 = torch(powered) -> [%repeater1:0]
           %torch2 = torch(powered) -> [%repeater2:0]
           %repeater1 = repeater(delay=1, powered) -> [%lamp:0]
           %repeater2 = repeater(delay=1, powered) -> [%lamp:0]
           %lamp = lamp(powered)
         }",
    ));
    assert_eq!(merged, ["torch1 torch2", "repeater1 repeater2"]);
}

#[test]
fn duplicates_in_loops_merge() {
    let merged = merged(graph(
        "circuit @clocks {
           %torch1 = torch(powered) -> [%repeater1:0]
           %repeater1 = repeater(delay=1) tick(delay=1, priority=high, order=0) -> [%torch1:0]
           %torch2 = torch(powered) -> [%repeater2:0]
           %repeater2 = repeater(delay=1) tick(delay=1, priority=high, order=1) -> [%torch2:0]
         }",
    ));
    assert_eq!(merged, ["torch1 torch2", "repeater1 repeater2"]);
}

#[test]
fn duplicates_powering_one_input_keep_the_lower_weight() {
    let merged = merged(graph(
        "circuit @weights {
           %lever = lever -> [%far:0, %near:0]
           %far = comparator -> [%reader:3]
           %near = comparator -> [%reader:1]
           %reader = comparator
         }",
    ));
    assert_eq!(merged, ["far near"]);
}

#[test]
fn nodes_merge_only_with_the_same_pending_tick() {
    let merged = merged(graph(
        "circuit @pending_ticks {
           %lever = lever(powered) -> [%soon1:0, %soon2:0, %later:0]
           %soon1 = repeater(delay=2) tick(delay=1, priority=high, order=0)
           %soon2 = repeater(delay=2) tick(delay=1, priority=high, order=1)
           %later = repeater(delay=2) tick(delay=2, priority=high)
         }",
    ));
    assert_eq!(merged, ["soon1 soon2"]);
}

#[test]
fn nodes_merge_only_if_both_are_observed_or_neither() {
    let mut graph = graph(
        "circuit @observed {
           %lever = lever -> [%seen1:0, %seen2:0, %unseen:0]
           %seen1 = torch(powered)
           %seen2 = torch(powered)
           %unseen = torch(powered)
         }",
    );
    let unseen = node_named(&graph, "unseen");
    graph[unseen].observed = false;
    assert_eq!(merged(graph), ["seen1 seen2"]);
}
