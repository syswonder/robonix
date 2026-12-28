"use strict";
const source = new URLSearchParams(location.search).get("map_id");
location.replace(source ? "/?" + new URLSearchParams({local_rebuild: source}) : "/");
