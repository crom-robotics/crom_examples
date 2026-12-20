#!/usr/bin/env node
// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// A component with a life cycle of its own: `ros2 run crom_examples heater_ts`.
//
// It starts unconfigured and does nothing until it is told from outside:
//
//     crom lifecycle list
//     crom lifecycle set /heater configure
//     crom lifecycle set /heater activate
//     crom lifecycle set /heater deactivate
//     crom lifecycle set /heater shutdown
//
// While it is active it heats, twice per second. It refuses to be cleaned up while it is still
// hot: the code of a transition can say no.

import { Component, init } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('heater');
  let temperature = 20.0;
  let target = 0.0;
  const onTransition = (transition: string): boolean => {
    if (transition === 'configure') {
      target = 23.0;
      component.info('Configured: the target is 23.0 degrees');
    } else if (transition === 'activate') {
      component.info('Activated: heating');
    } else if (transition === 'deactivate') {
      component.info('Deactivated: not heating');
    } else if (transition === 'cleanup') {
      if (temperature > 21.0) {
        component.warn(`Refusing to clean up: still at ${temperature.toFixed(1)} degrees`);
        return false;
      }
      target = 0.0;
      component.info('Cleaned up');
    } else if (transition === 'shutdown') {
      component.info('Shutting down');
    } else if (transition === 'error') {
      // After a fault (see the watchdog example): safe again, it may be configured anew.
      target = 0.0;
      component.error('Fault: not heating');
    }
    return true;
  };
  component.info('Waiting to be configured (crom lifecycle set /heater configure)');
  const report = await component.run({ hz: 2, start: 'unconfigured', onTransition }, (cycle) => {
    temperature += (target - temperature) * 0.25;
    console.log(`Cycle ${cycle.number}: ${temperature.toFixed(1)} degrees`);
  });
  component.info(`Stopped: ${report.steps} steps`);
}

init();
main();
