module.exports = {
    flowFile: 'flows.json',
    uiPort: process.env.PORT || 1880,
    httpStatic: '/data/public/',
    adminAuth: {
        type: "credentials",
        users: [{
            username: process.env.NODERED_ADMIN_USER || "admin",
            password: process.env.NODERED_ADMIN_PASS_HASH,
            permissions: "*"
        }]
    },
    editorTheme: {
        projects: {
            enabled: false
        }
    }
};