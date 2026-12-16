use crate::edge_scroll::ScreenEdge;
use crate::{Binds, FloatOrInt};

/// A touchpad surface edge region with bindings for the four swipe directions.
///
/// Example:
///
/// ```kdl
/// touchpad-edge "left" width=100 {
///     binds {
///         TouchpadEdgeUp { spawn "noctalia" "msg" "brightness-up" "5%"; }
///         TouchpadEdgeDown { spawn "noctalia" "msg" "brightness-down" "5%"; }
///     }
/// }
/// ```
///
/// `width` is in evdev units (this touchpad has 31 units/mm). Only one rule per
/// edge is used; additional rules for the same edge are ignored by the runtime.
#[derive(knuffel::Decode, Debug, PartialEq)]
pub struct TouchpadEdgeRule {
    #[knuffel(argument)]
    pub edge: ScreenEdge,
    #[knuffel(property, default = FloatOrInt(100.))]
    pub width: FloatOrInt<0, 65535>,
    #[knuffel(child)]
    pub binds: Binds,
}

#[cfg(test)]
mod tests {
    use crate::{Action, Config, Trigger};

    #[test]
    fn touchpad_edge_rules_parse() {
        let config = Config::parse_mem(
            r#"
            touchpad-edge "left" width=100 {
                binds {
                    TouchpadEdgeUp { spawn "noctalia" "msg" "brightness-up" "5%"; }
                    TouchpadEdgeDown cooldown-ms=50 { spawn "noctalia" "msg" "brightness-down" "5%"; }
                }
            }
            touchpad-edge "top" {
                binds {
                    TouchpadEdgeLeft { focus-column-left; }
                    TouchpadEdgeRight { focus-column-right; }
                }
            }
            "#,
        )
        .unwrap();

        assert_eq!(config.touchpad_edge.len(), 2);
        let left = &config.touchpad_edge[0];
        assert_eq!(left.width.0, 100.);
        assert_eq!(left.binds.0.len(), 2);
        assert_eq!(
            left.binds.0[0].key.trigger,
            Trigger::TouchpadEdgeUp
        );
        assert!(matches!(
            left.binds.0[0].press_action(),
            Some(Action::Spawn(_))
        ));
        assert_eq!(config.touchpad_edge[1].width.0, 100.);
    }
}
