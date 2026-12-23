#![allow(clippy::missing_safety_doc, clippy::needless_return)]

//! Test fixture exporting external `juiz` plugins (`process_factory`, `container_factory`,
//! `container_process_factory`, and `component`) from a single `cdylib` for integration tests.

pub mod standalone_process {
    use std::collections::HashMap;
    use std::sync::{Mutex, OnceLock};

    use juiz_sdk::prelude::*;

    fn counters() -> &'static Mutex<HashMap<i64, i64>> {
        static COUNTERS: OnceLock<Mutex<HashMap<i64, i64>>> = OnceLock::new();
        COUNTERS.get_or_init(|| Mutex::new(HashMap::new()))
    }

    #[juiz_process(
        description = "Standalone step counter process for dynamic plugin loading tests"
        arguments = {
            default = {
                slot = 0,
                delta = 1
            }
        }
    )]
    fn test_plugin_step_process(slot: i64, delta: i64) -> JuizResult<Capsule> {
        let mut map = counters()
            .lock()
            .map_err(|_| JuizError::MutexLockFailedError {
                error: "test_plugin_step_process counter lock poisoned".to_string(),
            })?;
        let entry = map.entry(slot).or_insert(0);
        if delta != 0 {
            *entry += delta;
        }
        let current = *entry;
        Ok(jvalue!({
            "slot": slot,
            "count": current,
            "delta": delta,
        })
        .into())
    }
}

pub mod standalone_container {
    use juiz_sdk::prelude::*;

    #[repr(Rust)]
    pub struct TestStandaloneContainer {
        pub accum: i64,
        pub ticks: i64,
    }

    #[juiz_container(
        description = "Standalone stateful container for dynamic plugin loading tests"
        arguments = {
            default = {
                initial_value = 0
            }
        }
    )]
    fn test_standalone_container(initial_value: i64) -> JuizResult<Box<TestStandaloneContainer>> {
        Ok(Box::new(TestStandaloneContainer {
            accum: initial_value,
            ticks: 0,
        }))
    }
}

pub mod standalone_container_process {
    use super::standalone_container::{self as test_standalone_container, TestStandaloneContainer};
    use juiz_sdk::prelude::*;

    #[juiz_container_process(
        container_type = "test_standalone_container"
        description = "Advances or queries TestStandaloneContainer state"
        arguments = {
            default = {
                step = 1
            }
        }
    )]
    fn test_standalone_container_step(
        container: &mut ContainerImpl<TestStandaloneContainer>,
        step: i64,
    ) -> JuizResult<Capsule> {
        if step != 0 {
            container.accum += step;
            container.ticks += 1;
        }
        Ok(jvalue!({
            "accum": container.accum,
            "ticks": container.ticks,
        })
        .into())
    }
}

pub mod sim_component {
    use juiz_sdk::prelude::*;

    #[juiz_component_process(
        description = "Stateless scaling process inside test_sim_component"
        arguments = {
            default = {
                input = 1.0,
                gain = 2.0
            }
        }
    )]
    fn test_component_scale(input: f64, gain: f64) -> JuizResult<Capsule> {
        Ok(jvalue!(input * gain).into())
    }

    #[repr(Rust)]
    pub struct TestComponentIntegrator {
        pub value: f64,
        pub steps: i64,
    }

    #[juiz_component_container(
        description = "Step-synchronized integrator container inside test_sim_component"
        arguments = {
            default = {
                initial = 0.0
            }
        }
    )]
    fn test_component_integrator(initial: f64) -> JuizResult<Box<TestComponentIntegrator>> {
        Ok(Box::new(TestComponentIntegrator {
            value: initial,
            steps: 0,
        }))
    }

    #[juiz_component_container_process(
        container_type = "test_component_integrator"
        description = "Integrates rate_per_step on each SimStepEC tick"
        arguments = {
            default = {
                rate_per_step = 1.0
            }
        }
    )]
    fn test_component_integrator_step(
        container: &mut ContainerImpl<TestComponentIntegrator>,
        rate_per_step: f64,
    ) -> JuizResult<Capsule> {
        container.value += rate_per_step;
        container.steps += 1;
        Ok(jvalue!({
            "value": container.value,
            "steps": container.steps,
        })
        .into())
    }

    #[juiz_component_container_process(
        container_type = "test_component_integrator"
        description = "Reads current integrated value and step count"
    )]
    fn test_component_integrator_get(
        container: &mut ContainerImpl<TestComponentIntegrator>,
    ) -> JuizResult<Capsule> {
        Ok(jvalue!({
            "value": container.value,
            "steps": container.steps,
        })
        .into())
    }

    #[juiz_component_container_process(
        container_type = "test_component_integrator"
        description = "Resets integrated value and clears step count"
        arguments = {
            default = {
                value = 0.0
            }
        }
    )]
    fn test_component_integrator_reset(
        container: &mut ContainerImpl<TestComponentIntegrator>,
        value: f64,
    ) -> JuizResult<Capsule> {
        container.value = value;
        container.steps = 0;
        Ok(jvalue!({
            "value": container.value,
            "steps": container.steps,
        })
        .into())
    }

    juiz_component_manifest!(
        component_name = "test_sim_component"
        containers = {
            test_component_integrator = [
                test_component_integrator_step,
                test_component_integrator_get,
                test_component_integrator_reset
            ]
        }
        processes = [
            test_component_scale
        ]
    );
}
