// SPDX-License-Identifier: MulanPSL-2.0

use std::io::{self, IsTerminal, Write};

use anyhow::{Context, Result};
use clap::{Subcommand, ValueEnum};
use serde::Serialize;

use crate::pb::keystone::{
    AdminCreateUserRequest, AdminDeleteUserRequest, AdminUpdateUserRequest, ChangePasswordRequest,
    GetSystemConfigRequest, ListUsersRequest, RegisterRequest, SystemKeystoneAdminCreateUser,
    SystemKeystoneAdminDeleteUser, SystemKeystoneAdminUpdateUser, SystemKeystoneChangePassword,
    SystemKeystoneGetSystemConfig, SystemKeystoneListUsers, SystemKeystoneRegister,
    SystemKeystoneUpdateProfile, SystemKeystoneUpdateSystemConfig, UpdateProfileRequest,
    UpdateSystemConfigRequest, User,
};

use super::DEFAULT_ENDPOINT;
use super::auth;

#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum SignupState {
    #[value(aliases = ["true", "enable", "enabled"])]
    On,
    #[value(aliases = ["false", "disable", "disabled"])]
    Off,
}

impl SignupState {
    fn as_bool(self) -> bool {
        matches!(self, Self::On)
    }
}

#[derive(Subcommand)]
pub enum UserAction {
    /// Show the currently authenticated Keystone user
    #[command(alias = "me")]
    Whoami {
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// Change the currently authenticated user's password
    #[command(alias = "change-password")]
    Passwd {
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
    },
    /// View or update the currently authenticated user's profile
    Profile {
        /// New display name (preserves existing value when omitted)
        #[arg(long)]
        display_name: Option<String>,
        /// New email address (pass "" to clear; preserves existing value when omitted)
        #[arg(long)]
        email: Option<String>,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// Create a user account as an administrator (works even when public signup is disabled)
    #[command(alias = "add")]
    Create {
        /// Username (3-64 characters: ASCII letters, numbers, '.', '_', '-')
        username: String,
        /// Display name (defaults to username)
        #[arg(long)]
        display_name: Option<String>,
        /// Email address
        #[arg(long, default_value = "")]
        email: String,
        /// Roles to grant (repeatable or comma-separated: user, admin; user is always included)
        #[arg(long = "role", value_delimiter = ',')]
        roles: Vec<String>,
        /// Create the account in a disabled state
        #[arg(long)]
        disabled: bool,
        /// Require the user to change their password on first login
        #[arg(long)]
        require_password_change: bool,
        /// Read a single password line from stdin instead of prompting interactively
        #[arg(long)]
        password_stdin: bool,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// Self-register a normal user account when public signup is enabled
    Register {
        /// Username (3-64 characters: ASCII letters, numbers, '.', '_', '-')
        username: String,
        /// Display name (defaults to username)
        #[arg(long)]
        display_name: Option<String>,
        /// Email address
        #[arg(long, default_value = "")]
        email: String,
        /// Read a single password line from stdin instead of prompting interactively
        #[arg(long)]
        password_stdin: bool,
        /// Save the newly created user's session as the active CLI session
        #[arg(long)]
        login: bool,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// List all Keystone user accounts (admin only)
    #[command(alias = "ls")]
    List {
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// Update a user's roles, enabled status, or voice-guard policy (admin only)
    #[command(alias = "edit")]
    Update {
        /// Target username or user_id
        target: String,
        /// Replace roles (repeatable or comma-separated: user, admin; user is always included)
        #[arg(long = "role", value_delimiter = ',')]
        roles: Vec<String>,
        /// Enable the user account
        #[arg(long, conflicts_with = "disable")]
        enable: bool,
        /// Disable the user account and revoke all active sessions
        #[arg(long, conflicts_with = "enable")]
        disable: bool,
        /// Enable or disable voice-guard verification for this user
        #[arg(long)]
        voice_guard: Option<bool>,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// Enable a user account (admin only)
    Enable {
        /// Target username or user_id
        target: String,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// Disable a user account and revoke all active sessions (admin only)
    Disable {
        /// Target username or user_id
        target: String,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
    /// Delete a user account (admin only)
    #[command(alias = "rm")]
    Delete {
        /// Target username or user_id
        target: String,
        /// Skip interactive confirmation prompt
        #[arg(short = 'y', long)]
        yes: bool,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
    },
    /// Show or toggle public self-registration (signup_enabled) (admin only)
    Signup {
        /// Desired public signup state (omit to query current setting)
        #[arg(value_enum)]
        state: Option<SignupState>,
        /// robonix-atlas endpoint used to discover Keystone
        #[arg(long, env = "ROBONIX_ATLAS", default_value = DEFAULT_ENDPOINT)]
        server: String,
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },
}

#[derive(Serialize)]
struct UserJson {
    user_id: String,
    username: String,
    display_name: String,
    email: String,
    enabled: bool,
    roles: Vec<String>,
    voice_guard_enabled: bool,
    voiceprint_enrolled: bool,
    password_change_required: bool,
    created_at_ms: u64,
    updated_at_ms: u64,
}

impl From<&User> for UserJson {
    fn from(user: &User) -> Self {
        Self {
            user_id: user.user_id.clone(),
            username: user.username.clone(),
            display_name: user.display_name.clone(),
            email: user.email.clone(),
            enabled: user.enabled,
            roles: user.roles.clone(),
            voice_guard_enabled: user.voice_guard_enabled,
            voiceprint_enrolled: user.voiceprint_enrolled,
            password_change_required: user.password_change_required,
            created_at_ms: user.created_at_ms,
            updated_at_ms: user.updated_at_ms,
        }
    }
}

pub async fn execute(action: UserAction) -> Result<()> {
    match action {
        UserAction::Whoami { server, json } => whoami(&server, json).await,
        UserAction::Passwd { server } => passwd(&server).await,
        UserAction::Profile {
            display_name,
            email,
            server,
            json,
        } => profile(&server, display_name, email, json).await,
        UserAction::Create {
            username,
            display_name,
            email,
            roles,
            disabled,
            require_password_change,
            password_stdin,
            server,
            json,
        } => {
            create(
                &server,
                username,
                display_name,
                email,
                roles,
                disabled,
                require_password_change,
                password_stdin,
                json,
            )
            .await
        }
        UserAction::Register {
            username,
            display_name,
            email,
            password_stdin,
            login,
            server,
            json,
        } => {
            register(
                &server,
                username,
                display_name,
                email,
                password_stdin,
                login,
                json,
            )
            .await
        }
        UserAction::List { server, json } => list(&server, json).await,
        UserAction::Update {
            target,
            roles,
            enable,
            disable,
            voice_guard,
            server,
            json,
        } => update(&server, &target, roles, enable, disable, voice_guard, json).await,
        UserAction::Enable {
            target,
            server,
            json,
        } => update(&server, &target, Vec::new(), true, false, None, json).await,
        UserAction::Disable {
            target,
            server,
            json,
        } => update(&server, &target, Vec::new(), false, true, None, json).await,
        UserAction::Delete {
            target,
            yes,
            server,
        } => delete(&server, &target, yes).await,
        UserAction::Signup {
            state,
            server,
            json,
        } => signup(&server, state, json).await,
    }
}

async fn whoami(server: &str, json: bool) -> Result<()> {
    let Some((endpoint, mut atlas)) = auth::try_connect_keystone(server).await? else {
        let local = auth::local_fallback_username();
        if json {
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "keystone_enabled": false,
                    "user_id": format!("local:{local}"),
                    "username": local,
                }))?
            );
        } else {
            println!("Keystone is not enabled on '{server}' (local user: {local}).");
        }
        return Ok(());
    };
    let token = auth::current_session_token(server, &endpoint)?;
    let user = auth::fetch_profile(&mut atlas, &token).await?;
    print_user(&user, json)
}

async fn passwd(server: &str) -> Result<()> {
    let (endpoint, atlas) = auth::connect_keystone(server).await?;
    let token = auth::current_session_token(server, &endpoint)?;
    let current_password = auth::prompt_password("Current password: ")?;
    let new_password =
        auth::prompt_confirmed_password("New password: ", "Confirm new password: ", false)?;
    auth::keystone_rpc::<SystemKeystoneChangePassword>(
        &atlas,
        ChangePasswordRequest {
            session_token: token,
            current_password,
            new_password,
        },
    )
    .await
    .context("Keystone password change failed")?;
    println!("Password updated. Other active sessions for this account were revoked.");
    Ok(())
}

async fn profile(
    server: &str,
    display_name: Option<String>,
    email: Option<String>,
    json: bool,
) -> Result<()> {
    let (endpoint, mut atlas) = auth::connect_keystone(server).await?;
    let token = auth::current_session_token(server, &endpoint)?;
    let current = auth::fetch_profile(&mut atlas, &token).await?;
    if display_name.is_none() && email.is_none() {
        return print_user(&current, json);
    }
    let next_display_name = display_name.unwrap_or(current.display_name);
    let next_email = email.unwrap_or(current.email);
    let updated = auth::keystone_rpc::<SystemKeystoneUpdateProfile>(
        &atlas,
        UpdateProfileRequest {
            session_token: token,
            display_name: next_display_name,
            email: next_email,
        },
    )
    .await
    .context("Keystone update profile failed")?
    .user
    .context("Keystone update profile response did not include a user")?;
    print_user(&updated, json)
}

#[allow(clippy::too_many_arguments)]
async fn create(
    server: &str,
    username: String,
    display_name: Option<String>,
    email: String,
    roles: Vec<String>,
    disabled: bool,
    require_password_change: bool,
    password_stdin: bool,
    json: bool,
) -> Result<()> {
    let username = username.trim().to_string();
    if username.is_empty() {
        anyhow::bail!("username cannot be empty");
    }
    let display_name = display_name.unwrap_or_else(|| username.clone());
    let (endpoint, atlas) = auth::connect_keystone(server).await?;
    let token = auth::current_session_token(server, &endpoint)?;
    let password =
        auth::prompt_confirmed_password("Password: ", "Confirm password: ", password_stdin)?;
    let created = auth::keystone_rpc::<SystemKeystoneAdminCreateUser>(
        &atlas,
        AdminCreateUserRequest {
            session_token: token,
            username,
            display_name,
            email,
            password,
            roles,
            enabled: !disabled,
            password_change_required: require_password_change,
        },
    )
    .await
    .context("Keystone create user failed")?
    .user
    .context("Keystone create user response did not include a user")?;
    print_user(&created, json)
}

async fn register(
    server: &str,
    username: String,
    display_name: Option<String>,
    email: String,
    password_stdin: bool,
    save_session: bool,
    json: bool,
) -> Result<()> {
    let username = username.trim().to_string();
    if username.is_empty() {
        anyhow::bail!("username cannot be empty");
    }
    let display_name = display_name.unwrap_or_else(|| username.clone());
    let (endpoint, mut atlas) = auth::connect_keystone(server).await?;
    let password =
        auth::prompt_confirmed_password("Password: ", "Confirm password: ", password_stdin)?;
    let response = auth::keystone_rpc::<SystemKeystoneRegister>(
        &atlas,
        RegisterRequest {
            username,
            display_name,
            email,
            password,
        },
    )
    .await
    .context("Keystone register failed")?;
    let user = response
        .user
        .context("Keystone register response did not include a user")?;
    if save_session {
        auth::save_login_session(
            &mut atlas,
            &endpoint,
            response.session_token,
            response.expires_at_ms,
        )
        .await?;
    } else if !response.session_token.is_empty()
        && let Err(error) = auth::revoke_token(&mut atlas, &response.session_token).await
    {
        robonix_scribe::warn!("revoke temporary registration session failed: {error:#}");
    }
    print_user(&user, json)
}

async fn list(server: &str, json: bool) -> Result<()> {
    let (endpoint, atlas) = auth::connect_keystone(server).await?;
    let token = auth::current_session_token(server, &endpoint)?;
    let users = auth::keystone_rpc::<SystemKeystoneListUsers>(
        &atlas,
        ListUsersRequest {
            session_token: token,
        },
    )
    .await
    .context("Keystone list users failed")?
    .users;
    if json {
        let items: Vec<UserJson> = users.iter().map(UserJson::from).collect();
        println!("{}", serde_json::to_string_pretty(&items)?);
        return Ok(());
    }
    if users.is_empty() {
        println!("No users found.");
        return Ok(());
    }
    print_users_table(&users);
    Ok(())
}

async fn update(
    server: &str,
    target: &str,
    roles: Vec<String>,
    enable: bool,
    disable: bool,
    voice_guard: Option<bool>,
    json: bool,
) -> Result<()> {
    if roles.is_empty() && !enable && !disable && voice_guard.is_none() {
        anyhow::bail!("specify at least one of --role, --enable, --disable, or --voice-guard");
    }
    let (endpoint, atlas) = auth::connect_keystone(server).await?;
    let token = auth::current_session_token(server, &endpoint)?;
    let users = auth::keystone_rpc::<SystemKeystoneListUsers>(
        &atlas,
        ListUsersRequest {
            session_token: token.clone(),
        },
    )
    .await
    .context("Keystone list users failed")?
    .users;
    let existing = resolve_target_user(&users, target)?;
    let next_enabled = if enable {
        true
    } else if disable {
        false
    } else {
        existing.enabled
    };
    let next_roles = if roles.is_empty() {
        existing.roles.clone()
    } else {
        roles
    };
    let next_voice_guard = voice_guard.unwrap_or(existing.voice_guard_enabled);

    let updated = auth::keystone_rpc::<SystemKeystoneAdminUpdateUser>(
        &atlas,
        AdminUpdateUserRequest {
            session_token: token,
            target_user_id: existing.user_id.clone(),
            enabled: next_enabled,
            roles: next_roles,
            voice_guard_enabled: next_voice_guard,
        },
    )
    .await
    .context("Keystone update user failed")?
    .user
    .context("Keystone update user response did not include a user")?;
    print_user(&updated, json)
}

async fn delete(server: &str, target: &str, yes: bool) -> Result<()> {
    let (endpoint, atlas) = auth::connect_keystone(server).await?;
    let token = auth::current_session_token(server, &endpoint)?;
    let users = auth::keystone_rpc::<SystemKeystoneListUsers>(
        &atlas,
        ListUsersRequest {
            session_token: token.clone(),
        },
    )
    .await
    .context("Keystone list users failed")?
    .users;
    let existing = resolve_target_user(&users, target)?;
    if !yes {
        if !io::stdin().is_terminal() {
            anyhow::bail!(
                "refusing to delete user '{}' ({}) without --yes on non-interactive stdin",
                existing.username,
                existing.user_id
            );
        }
        eprint!(
            "Delete user '{}' ({})? [y/N]: ",
            existing.username, existing.user_id
        );
        io::stderr().flush()?;
        let mut answer = String::new();
        io::stdin().read_line(&mut answer)?;
        if !matches!(answer.trim().to_ascii_lowercase().as_str(), "y" | "yes") {
            println!("Aborted.");
            return Ok(());
        }
    }
    auth::keystone_rpc::<SystemKeystoneAdminDeleteUser>(
        &atlas,
        AdminDeleteUserRequest {
            session_token: token,
            target_user_id: existing.user_id.clone(),
        },
    )
    .await
    .context("Keystone delete user failed")?;
    println!(
        "Deleted user '{}' ({}).",
        existing.username, existing.user_id
    );
    Ok(())
}

async fn signup(server: &str, state: Option<SignupState>, json: bool) -> Result<()> {
    let (endpoint, atlas) = auth::connect_keystone(server).await?;
    let token = auth::current_session_token(server, &endpoint)?;
    let signup_enabled = match state {
        None => {
            auth::keystone_rpc::<SystemKeystoneGetSystemConfig>(
                &atlas,
                GetSystemConfigRequest {
                    session_token: token,
                },
            )
            .await
            .context("Keystone get system config failed")?
            .signup_enabled
        }
        Some(desired) => {
            auth::keystone_rpc::<SystemKeystoneUpdateSystemConfig>(
                &atlas,
                UpdateSystemConfigRequest {
                    session_token: token,
                    signup_enabled: desired.as_bool(),
                },
            )
            .await
            .context("Keystone update system config failed")?
            .signup_enabled
        }
    };
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&serde_json::json!({
                "signup_enabled": signup_enabled,
            }))?
        );
    } else {
        println!("signup_enabled: {signup_enabled}");
    }
    Ok(())
}

fn resolve_target_user<'a>(users: &'a [User], target: &str) -> Result<&'a User> {
    let trimmed = target.trim();
    if trimmed.is_empty() {
        anyhow::bail!("target user cannot be empty");
    }
    if let Some(user) = users.iter().find(|user| user.user_id == trimmed) {
        return Ok(user);
    }
    let normalized = trimmed.to_ascii_lowercase();
    if let Some(user) = users.iter().find(|user| user.username == normalized) {
        return Ok(user);
    }
    anyhow::bail!("user '{trimmed}' not found")
}

fn print_user(user: &User, json: bool) -> Result<()> {
    if json {
        println!("{}", serde_json::to_string_pretty(&UserJson::from(user))?);
        return Ok(());
    }
    let roles = if user.roles.is_empty() {
        "-".to_string()
    } else {
        user.roles.join(",")
    };
    let email = if user.email.is_empty() {
        "-".to_string()
    } else {
        user.email.clone()
    };
    println!("username:                 {}", user.username);
    println!("user_id:                  {}", user.user_id);
    println!("display_name:             {}", user.display_name);
    println!("email:                    {email}");
    println!("roles:                    {roles}");
    println!("enabled:                  {}", user.enabled);
    println!("voice_guard_enabled:      {}", user.voice_guard_enabled);
    println!("voiceprint_enrolled:      {}", user.voiceprint_enrolled);
    println!(
        "password_change_required: {}",
        user.password_change_required
    );
    Ok(())
}

fn print_users_table(users: &[User]) {
    let rows: Vec<[String; 8]> = users
        .iter()
        .map(|u| {
            [
                u.username.clone(),
                u.user_id.clone(),
                if u.roles.is_empty() {
                    "-".to_string()
                } else {
                    u.roles.join(",")
                },
                if u.enabled { "yes" } else { "no" }.to_string(),
                if u.voice_guard_enabled { "on" } else { "off" }.to_string(),
                if u.password_change_required {
                    "yes"
                } else {
                    "no"
                }
                .to_string(),
                u.display_name.clone(),
                if u.email.is_empty() {
                    "-".to_string()
                } else {
                    u.email.clone()
                },
            ]
        })
        .collect();
    let headers = [
        "USERNAME",
        "USER_ID",
        "ROLES",
        "ENABLED",
        "VOICE_GUARD",
        "PWD_CHANGE",
        "DISPLAY_NAME",
        "EMAIL",
    ];
    let mut widths: [usize; 8] = headers.map(str::len);
    for row in &rows {
        for (i, cell) in row.iter().enumerate() {
            widths[i] = widths[i].max(cell.len());
        }
    }
    let print_row = |cells: &[&str; 8]| {
        println!(
            "{:<w0$}  {:<w1$}  {:<w2$}  {:<w3$}  {:<w4$}  {:<w5$}  {:<w6$}  {}",
            cells[0],
            cells[1],
            cells[2],
            cells[3],
            cells[4],
            cells[5],
            cells[6],
            cells[7],
            w0 = widths[0],
            w1 = widths[1],
            w2 = widths[2],
            w3 = widths[3],
            w4 = widths[4],
            w5 = widths[5],
            w6 = widths[6],
        );
    };
    print_row(&headers);
    for row in &rows {
        let refs = [
            row[0].as_str(),
            row[1].as_str(),
            row[2].as_str(),
            row[3].as_str(),
            row[4].as_str(),
            row[5].as_str(),
            row[6].as_str(),
            row[7].as_str(),
        ];
        print_row(&refs);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_user(user_id: &str, username: &str) -> User {
        User {
            user_id: user_id.to_string(),
            username: username.to_string(),
            display_name: username.to_string(),
            email: String::new(),
            enabled: true,
            roles: vec!["user".to_string()],
            voice_guard_enabled: false,
            voiceprint_enrolled: false,
            password_change_required: false,
            created_at_ms: 0,
            updated_at_ms: 0,
        }
    }

    #[test]
    fn resolves_target_by_id_or_case_insensitive_username() {
        let users = vec![
            sample_user("user_111", "admin"),
            sample_user("user_222", "alice"),
        ];
        assert_eq!(
            resolve_target_user(&users, "user_222").unwrap().username,
            "alice"
        );
        assert_eq!(
            resolve_target_user(&users, "Alice").unwrap().user_id,
            "user_222"
        );
        assert!(resolve_target_user(&users, "bob").is_err());
        assert!(resolve_target_user(&users, "   ").is_err());
    }

    #[test]
    fn signup_state_maps_to_bool() {
        assert!(SignupState::On.as_bool());
        assert!(!SignupState::Off.as_bool());
    }
}
