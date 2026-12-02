// FUNCTION


const TTL_MS = 60000;

let parsed = null;
if (msg.payload && typeof msg.payload === "object" && !Buffer.isBuffer(msg.payload)) {
    // Já chegou como objeto JSON do mqtt in (auto-detect / parsed JSON)
    parsed = msg.payload;
} else {
    let raw = Buffer.isBuffer(msg.payload)
        ? msg.payload.toString("utf8").trim()
        : String(msg.payload).trim();
    try {
        if (raw.startsWith("{") && raw.includes('"m":') && raw.includes('"n":')) {
            parsed = JSON.parse(raw);
        }
    } catch (e) {
        parsed = null;
    }
}

// se não for fragmento, segue direto para o Decrypt
if (!parsed || parsed.m === undefined || !parsed.i || !parsed.n || parsed.d === undefined) {
    return msg;
}

// buffer em memória do nó indexado por (tópico + msgId)
let store = context.get("reassemblyStore") || {};
const now = Date.now();

// limpeza de quadros órfãos expirados
for (const k of Object.keys(store)) {
    if (now - store[k].ts > TTL_MS) delete store[k];
}

const key = `${msg.topic}::${parsed.m}`;
if (!store[key]) {
    store[key] = {
        total: Number(parsed.n),
        parts: {},
        ts: now
    };
}

// armazena por índice (deduplica automaticamente reenvios do QoS 1)
store[key].parts[Number(parsed.i)] = parsed.d;
store[key].ts = now;

// verifica se todas as partes (1..n) já chegaram
const entry = store[key];
const receivedCount = Object.keys(entry.parts).length;

if (receivedCount === entry.total) {
    let fullPayload = "";
    for (let idx = 1; idx <= entry.total; idx++) {
        if (entry.parts[idx] === undefined) {
            // Segurança extra caso algum índice falte
            context.set("reassemblyStore", store);
            return null;
        }
        fullPayload += entry.parts[idx];
    }

    delete store[key];
    context.set("reassemblyStore", store);

    msg.payload = fullPayload; // Payload reconstruído (pronto p/ AES-GCM decrypt)
    msg.reassembled = { msgId: parsed.m, parts: entry.total };
    return msg;
}

context.set("reassemblyStore", store);
return null; // Ainda aguardando as demais partes