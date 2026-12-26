/**
 * Base Controller Interface
 *
 * All robot controllers should extend this class.
 *
 * Asynchronous control loop:
 * - step() runs once per control cycle (50 Hz by default).
 * - Physics advances decimation substeps per control cycle.
 * - Controllers set actuator targets in step().
 */

export class BaseController {
  constructor() {
    this.initialized = false;
  }

  /**
   * Initialize the controller with model and data
   * May asynchronously load controller resources.
   * @param {object} model - MuJoCo model
   * @param {object} data - MuJoCo data
   * @param {object} mujoco - MuJoCo WASM module
   */
  async initialize(model, data, mujoco) {
    throw new Error('initialize() must be implemented by subclass');
  }

  /**
   * Reset the controller to initial state
   * @param {object} model - MuJoCo model
   * @param {object} data - MuJoCo data
   */
  reset(model, data) {
    throw new Error('reset() must be implemented by subclass');
  }

  /**
   * Asynchronous step, once per control cycle.
   * Read keyboard state and set data.ctrl here.
   * @param {object} keyStates - Current keyboard states
   * @param {object} model - MuJoCo model
   * @param {object} data - MuJoCo data
   * @param {object} mujoco - MuJoCo WASM module
   */
  async step(keyStates, model, data, mujoco) {
    throw new Error('step() must be implemented by subclass');
  }

  /**
   * Get the list of keys this controller uses
   * @returns {string[]}
   */
  getControlKeys() {
    throw new Error('getControlKeys() must be implemented by subclass');
  }

  /**
   * Get description for GUI display
   * @returns {string}
   */
  getDescription() {
    throw new Error('getDescription() must be implemented by subclass');
  }
}
