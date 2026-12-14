// SPDX-License-Identifier: GPL-2.0-only
/*
 * The IPC router sockets of the vendor kernels (AF_MSM_IPC) on top of QRTR.
 *
 * QRTR is the IPC router of the vendor kernels with another socket
 * interface: the packets on the wire are the same, and so are the node and
 * port numbers, the services with their instances and the control messages.
 * The user space of the vendor (the QMI libraries of the RIL, of the sensor
 * daemon and so on) was built for the old interface, with its own address
 * family, socket address and ioctls. Every socket of that family is backed
 * by a QRTR socket here, to which the data goes as it is, with the address
 * translated.
 *
 * What the old interface has and QRTR does not:
 *
 * - A lookup of the servers of a service by ioctl. The servers are learnt
 *   from the name service through a lookup socket of the module and kept in
 *   a list.
 * - A socket can be made a control port, upon which it is sent the control
 *   messages about servers and clients coming and going. Its QRTR socket
 *   registers a lookup for everything with the name service, whose
 *   notifications are those control messages.
 * - Sending to the name of a service, and binding to one, which announces a
 *   server.
 */

#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/net.h>
#include <linux/poll.h>
#include <linux/qrtr.h>
#include <linux/slab.h>
#include <linux/socket.h>
#include <linux/uaccess.h>
#include <linux/uio.h>
#include <linux/workqueue.h>
#include <net/sock.h>

/* The number the vendor kernels gave it. Mainline has AF_IB there, which no
 * socket is made of. */
#define AF_MSM_IPC			27

#define MSM_IPC_ADDR_NAME		1
#define MSM_IPC_ADDR_ID			2

struct msm_ipc_port_addr {
	u32 node_id;
	u32 port_id;
};

struct msm_ipc_port_name {
	u32 service;
	u32 instance;
};

struct msm_ipc_addr {
	unsigned char addrtype;
	union {
		struct msm_ipc_port_addr port_addr;
		struct msm_ipc_port_name port_name;
	} addr;
};

struct sockaddr_msm_ipc {
	unsigned short family;
	struct msm_ipc_addr address;
	unsigned char reserved;
};

struct msm_ipc_server_info {
	u32 node_id;
	u32 port_id;
	u32 service;
	u32 instance;
};

struct server_lookup_args {
	struct msm_ipc_port_name port_name;
	int num_entries_in_array;
	int num_entries_found;
	u32 lookup_mask;
	struct msm_ipc_server_info srv_info[];
};

#define IPC_ROUTER_IOCTL_MAGIC		0xc3
#define IPC_ROUTER_IOCTL_GET_VERSION \
	_IOR(IPC_ROUTER_IOCTL_MAGIC, 0, unsigned int)
#define IPC_ROUTER_IOCTL_GET_MTU \
	_IOR(IPC_ROUTER_IOCTL_MAGIC, 1, unsigned int)
#define IPC_ROUTER_IOCTL_LOOKUP_SERVER \
	_IOWR(IPC_ROUTER_IOCTL_MAGIC, 2, struct sockaddr_msm_ipc)
#define IPC_ROUTER_IOCTL_GET_CURR_PKT_SIZE \
	_IOR(IPC_ROUTER_IOCTL_MAGIC, 3, unsigned int)
#define IPC_ROUTER_IOCTL_BIND_CONTROL_PORT \
	_IOR(IPC_ROUTER_IOCTL_MAGIC, 4, unsigned int)
#define IPC_ROUTER_IOCTL_CONFIG_SEC_RULES_NR	5

#define IPC_ROUTER_V1			1
/* MAX_IPC_PKT_SIZE less the header, as the vendor kernels have it */
#define MSM_IPC_MTU			(66000 - 12)
#define MSM_IPC_MAX_LOOKUP		512

struct msm_ipc_sock {
	/* Must be first */
	struct sock sk;
	struct socket *qrtr;
	bool control;
};

struct msm_ipc_server {
	struct list_head list;
	u32 service;
	u32 instance;
	u32 node;
	u32 port;
};

static LIST_HEAD(msm_ipc_servers);
static DEFINE_MUTEX(msm_ipc_servers_lock);
static struct socket *msm_ipc_lookup_sock;
static struct work_struct msm_ipc_lookup_work;

static struct msm_ipc_sock *msm_ipc_sk(struct sock *sk)
{
	return container_of(sk, struct msm_ipc_sock, sk);
}

/* Send a control packet from a QRTR socket to the name service */
static int msm_ipc_send_ctrl(struct socket *qrtr, struct qrtr_ctrl_pkt *pkt)
{
	struct sockaddr_qrtr sq;
	struct msghdr msg = { };
	struct kvec iv = { pkt, sizeof(*pkt) };
	int ret;

	ret = kernel_getsockname(qrtr, (struct sockaddr *)&sq);
	if (ret < 0)
		return ret;

	if (pkt->cmd == cpu_to_le32(QRTR_TYPE_NEW_SERVER)) {
		pkt->server.node = cpu_to_le32(sq.sq_node);
		pkt->server.port = cpu_to_le32(sq.sq_port);
	}

	sq.sq_port = QRTR_PORT_CTRL;
	msg.msg_name = &sq;
	msg.msg_namelen = sizeof(sq);

	ret = kernel_sendmsg(qrtr, &msg, &iv, 1, sizeof(*pkt));

	return ret < 0 ? ret : 0;
}

/* Have the name service tell a QRTR socket of every server there is */
static int msm_ipc_lookup_all(struct socket *qrtr)
{
	struct qrtr_ctrl_pkt pkt = {
		.cmd = cpu_to_le32(QRTR_TYPE_NEW_LOOKUP),
	};

	return msm_ipc_send_ctrl(qrtr, &pkt);
}

/* The end of the list of a lookup: a server that is all zeroes */
static bool msm_ipc_is_lookup_end(const struct qrtr_ctrl_pkt *pkt, int len)
{
	return len >= sizeof(*pkt) &&
	       pkt->cmd == cpu_to_le32(QRTR_TYPE_NEW_SERVER) &&
	       !pkt->server.service && !pkt->server.instance &&
	       !pkt->server.node && !pkt->server.port;
}

static void msm_ipc_server_add(u32 service, u32 instance, u32 node, u32 port)
{
	struct msm_ipc_server *srv;

	list_for_each_entry(srv, &msm_ipc_servers, list) {
		if (srv->node == node && srv->port == port) {
			srv->service = service;
			srv->instance = instance;
			return;
		}
	}

	srv = kzalloc(sizeof(*srv), GFP_KERNEL);
	if (!srv)
		return;

	srv->service = service;
	srv->instance = instance;
	srv->node = node;
	srv->port = port;
	list_add_tail(&srv->list, &msm_ipc_servers);
}

static void msm_ipc_server_del(u32 node, u32 port)
{
	struct msm_ipc_server *srv, *tmp;

	list_for_each_entry_safe(srv, tmp, &msm_ipc_servers, list) {
		if (srv->node == node && srv->port == port) {
			list_del(&srv->list);
			kfree(srv);
		}
	}
}

static void msm_ipc_lookup_work_fn(struct work_struct *work)
{
	struct socket *sock = msm_ipc_lookup_sock;
	struct qrtr_ctrl_pkt pkt;
	struct sockaddr_qrtr sq;
	int len;

	for (;;) {
		struct msghdr msg = {
			.msg_name = &sq,
			.msg_namelen = sizeof(sq),
		};
		struct kvec iv = { &pkt, sizeof(pkt) };

		len = kernel_recvmsg(sock, &msg, &iv, 1, sizeof(pkt),
				     MSG_DONTWAIT);
		if (len < 0)
			break;

		if (sq.sq_port != QRTR_PORT_CTRL || len < sizeof(pkt))
			continue;

		mutex_lock(&msm_ipc_servers_lock);
		switch (le32_to_cpu(pkt.cmd)) {
		case QRTR_TYPE_NEW_SERVER:
			if (!msm_ipc_is_lookup_end(&pkt, len))
				msm_ipc_server_add(le32_to_cpu(pkt.server.service),
						   le32_to_cpu(pkt.server.instance),
						   le32_to_cpu(pkt.server.node),
						   le32_to_cpu(pkt.server.port));
			break;
		case QRTR_TYPE_DEL_SERVER:
			msm_ipc_server_del(le32_to_cpu(pkt.server.node),
					   le32_to_cpu(pkt.server.port));
			break;
		}
		mutex_unlock(&msm_ipc_servers_lock);
	}
}

static void msm_ipc_lookup_data_ready(struct sock *sk)
{
	schedule_work(&msm_ipc_lookup_work);
}

static void msm_ipc_lookup_no_data_ready(struct sock *sk)
{
}

/*
 * The lookup socket is made with the first socket of the family rather than
 * with the module, by which time QRTR and its name service are there.
 */
static int msm_ipc_lookup_start(void)
{
	struct socket *sock;
	int ret = 0;

	mutex_lock(&msm_ipc_servers_lock);
	if (msm_ipc_lookup_sock)
		goto out;

	ret = sock_create_kern(&init_net, AF_QIPCRTR, SOCK_DGRAM, PF_QIPCRTR,
			       &sock);
	if (ret < 0)
		goto out;

	sock->sk->sk_data_ready = msm_ipc_lookup_data_ready;
	sock->sk->sk_error_report = msm_ipc_lookup_data_ready;
	msm_ipc_lookup_sock = sock;

	ret = msm_ipc_lookup_all(sock);
	if (ret < 0) {
		msm_ipc_lookup_sock = NULL;
		sock_release(sock);
	}
out:
	mutex_unlock(&msm_ipc_servers_lock);

	return ret;
}

/*
 * The servers of a service, of which the instance is the one given under the
 * mask. Returns how many there are, of which up to max are stored.
 */
static int msm_ipc_lookup_servers(const struct msm_ipc_port_name *name,
				  u32 mask, struct msm_ipc_server_info *info,
				  int max)
{
	struct msm_ipc_server *srv;
	int n = 0;

	mutex_lock(&msm_ipc_servers_lock);
	list_for_each_entry(srv, &msm_ipc_servers, list) {
		if (srv->service != name->service ||
		    (srv->instance & mask) != name->instance)
			continue;

		if (n < max) {
			info[n].node_id = srv->node;
			info[n].port_id = srv->port;
			info[n].service = srv->service;
			info[n].instance = srv->instance;
		}
		n++;
	}
	mutex_unlock(&msm_ipc_servers_lock);

	return n;
}

static int msm_ipc_release(struct socket *sock)
{
	struct sock *sk = sock->sk;

	if (!sk)
		return 0;

	sock_orphan(sk);
	sock->sk = NULL;
	if (msm_ipc_sk(sk)->qrtr)
		sock_release(msm_ipc_sk(sk)->qrtr);
	sock_put(sk);

	return 0;
}

/* Binding to the name of a service announces a server of it */
static int msm_ipc_bind(struct socket *sock, struct sockaddr_unsized *saddr,
			int len)
{
	struct sockaddr_msm_ipc *addr = (struct sockaddr_msm_ipc *)saddr;
	struct msm_ipc_sock *ipc = msm_ipc_sk(sock->sk);
	struct qrtr_ctrl_pkt pkt = { };

	if (len < sizeof(*addr) || addr->family != AF_MSM_IPC)
		return -EINVAL;

	if (addr->address.addrtype != MSM_IPC_ADDR_NAME)
		return -EINVAL;

	pkt.cmd = cpu_to_le32(QRTR_TYPE_NEW_SERVER);
	pkt.server.service = cpu_to_le32(addr->address.addr.port_name.service);
	pkt.server.instance = cpu_to_le32(addr->address.addr.port_name.instance);

	return msm_ipc_send_ctrl(ipc->qrtr, &pkt);
}

static int msm_ipc_sendmsg(struct socket *sock, struct msghdr *msg, size_t len)
{
	DECLARE_SOCKADDR(struct sockaddr_msm_ipc *, addr, msg->msg_name);
	struct msm_ipc_sock *ipc = msm_ipc_sk(sock->sk);
	struct msm_ipc_server_info info;
	struct sockaddr_qrtr sq = { .sq_family = AF_QIPCRTR };
	struct msghdr qmsg = *msg;

	if (!addr || msg->msg_namelen < sizeof(*addr) ||
	    addr->family != AF_MSM_IPC)
		return -EINVAL;

	switch (addr->address.addrtype) {
	case MSM_IPC_ADDR_ID:
		sq.sq_node = addr->address.addr.port_addr.node_id;
		sq.sq_port = addr->address.addr.port_addr.port_id;
		break;
	case MSM_IPC_ADDR_NAME:
		if (!msm_ipc_lookup_servers(&addr->address.addr.port_name, ~0,
					    &info, 1))
			return -ENODEV;
		sq.sq_node = info.node_id;
		sq.sq_port = info.port_id;
		break;
	default:
		return -EINVAL;
	}

	/*
	 * The old router had no port there. QRTR takes what is sent to it as
	 * a control message of the type in its first word, and the QMI
	 * libraries answer what they think is a request from it: a reply of
	 * type 2 would be a HELLO, to which the name service sends every
	 * server again, and so on.
	 */
	if (sq.sq_port == QRTR_PORT_CTRL)
		return -EINVAL;

	qmsg.msg_name = &sq;
	qmsg.msg_namelen = sizeof(sq);
	qmsg.msg_control = NULL;
	qmsg.msg_controllen = 0;

	return sock_sendmsg(ipc->qrtr, &qmsg);
}

/*
 * Messages of QRTR the old router never sent: the end of a lookup, and the
 * control messages QRTR sends to every socket (the name service tells one
 * that said HELLO of every server, and a server is told of the clients that
 * go away). The old router sent control messages to the control ports only,
 * and the QMI libraries take anything else for a request.
 */
static bool msm_ipc_is_junk(struct msm_ipc_sock *ipc, struct sockaddr_qrtr *sq,
			    void *buf, int len)
{
	if (sq->sq_port != QRTR_PORT_CTRL)
		return false;

	return !ipc->control || msm_ipc_is_lookup_end(buf, len);
}

/*
 * Drop the messages above from the head of the queue, so that poll does not
 * report a socket readable for them alone: the QMI libraries poll, then read
 * without waiting, and give up on the socket on an EAGAIN.
 */
static void msm_ipc_drop_junk(struct msm_ipc_sock *ipc)
{
	struct qrtr_ctrl_pkt pkt;
	struct sockaddr_qrtr sq;
	int len;

	for (;;) {
		struct msghdr qmsg = {
			.msg_name = &sq,
			.msg_namelen = sizeof(sq),
		};
		struct kvec iv = { &pkt, sizeof(pkt) };

		len = kernel_recvmsg(ipc->qrtr, &qmsg, &iv, 1, sizeof(pkt),
				     MSG_DONTWAIT | MSG_PEEK);
		if (len < 0 || !msm_ipc_is_junk(ipc, &sq, &pkt, len))
			return;

		kernel_recvmsg(ipc->qrtr, &qmsg, &iv, 1, sizeof(pkt),
			       MSG_DONTWAIT);
	}
}

static int msm_ipc_recvmsg(struct socket *sock, struct msghdr *msg,
			   size_t size, int flags)
{
	DECLARE_SOCKADDR(struct sockaddr_msm_ipc *, addr, msg->msg_name);
	struct msm_ipc_sock *ipc = msm_ipc_sk(sock->sk);
	struct sockaddr_qrtr sq;
	void *buf;
	int len;

	size = min_t(size_t, size, MSM_IPC_MTU);
	buf = kvmalloc(max_t(size_t, size, sizeof(struct qrtr_ctrl_pkt)),
		       GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	for (;;) {
		struct msghdr qmsg = {
			.msg_name = &sq,
			.msg_namelen = sizeof(sq),
		};
		struct kvec iv = { buf, size };

		len = kernel_recvmsg(ipc->qrtr, &qmsg, &iv, 1, size,
				     flags & (MSG_DONTWAIT | MSG_PEEK));
		if (len < 0)
			goto out;

		if (qmsg.msg_flags & MSG_TRUNC)
			msg->msg_flags |= MSG_TRUNC;

		if (msm_ipc_is_junk(ipc, &sq, buf, len)) {
			/* take a peeked one off the queue */
			if (flags & MSG_PEEK) {
				struct msghdr dmsg = { };

				kernel_recvmsg(ipc->qrtr, &dmsg, &iv, 1, size,
					       MSG_DONTWAIT);
			}
			continue;
		}

		break;
	}

	if (copy_to_iter(buf, len, &msg->msg_iter) != len) {
		len = -EFAULT;
		goto out;
	}

	if (addr) {
		memset(addr, 0, sizeof(*addr));
		addr->family = AF_MSM_IPC;
		addr->address.addrtype = MSM_IPC_ADDR_ID;
		addr->address.addr.port_addr.node_id = sq.sq_node;
		addr->address.addr.port_addr.port_id = sq.sq_port;
		msg->msg_namelen = sizeof(*addr);
	}
out:
	kvfree(buf);

	return len;
}

static __poll_t msm_ipc_poll(struct file *file, struct socket *sock,
			     poll_table *wait)
{
	struct msm_ipc_sock *ipc = msm_ipc_sk(sock->sk);

	msm_ipc_drop_junk(ipc);

	return ipc->qrtr->ops->poll(file, ipc->qrtr, wait);
}

static int msm_ipc_ioctl_lookup(void __user *argp)
{
	struct msm_ipc_server_info *info = NULL;
	struct server_lookup_args args;
	int n, ret = 0;

	if (copy_from_user(&args, argp, sizeof(args)))
		return -EFAULT;

	if (args.num_entries_in_array < 0 ||
	    args.num_entries_in_array > MSM_IPC_MAX_LOOKUP)
		return -EINVAL;

	if (args.num_entries_in_array) {
		info = kcalloc(args.num_entries_in_array, sizeof(*info),
			       GFP_KERNEL);
		if (!info)
			return -ENOMEM;
	}

	args.num_entries_found =
		msm_ipc_lookup_servers(&args.port_name, args.lookup_mask,
				       info, args.num_entries_in_array);
	n = min(args.num_entries_found, args.num_entries_in_array);

	if (copy_to_user(argp, &args, sizeof(args)) ||
	    (n && copy_to_user(argp + sizeof(args), info, n * sizeof(*info))))
		ret = -EFAULT;

	kfree(info);

	return ret;
}

static int msm_ipc_ioctl(struct socket *sock, unsigned int cmd,
			 unsigned long arg)
{
	struct msm_ipc_sock *ipc = msm_ipc_sk(sock->sk);
	void __user *argp = (void __user *)arg;
	int ret;

	switch (cmd) {
	case IPC_ROUTER_IOCTL_GET_VERSION:
		return put_user(IPC_ROUTER_V1, (unsigned int __user *)argp);
	case IPC_ROUTER_IOCTL_GET_MTU:
		return put_user(MSM_IPC_MTU, (unsigned int __user *)argp);
	case IPC_ROUTER_IOCTL_GET_CURR_PKT_SIZE: {
		struct sk_buff *skb;
		struct sock *qsk = ipc->qrtr->sk;

		/* The size of the next packet is what the ioctl returns */
		lock_sock(qsk);
		skb = skb_peek(&qsk->sk_receive_queue);
		ret = skb ? skb->len : 0;
		release_sock(qsk);
		return ret;
	}
	case IPC_ROUTER_IOCTL_LOOKUP_SERVER:
		return msm_ipc_ioctl_lookup(argp);
	case IPC_ROUTER_IOCTL_BIND_CONTROL_PORT:
		lock_sock(sock->sk);
		ret = ipc->control ? 0 : msm_ipc_lookup_all(ipc->qrtr);
		if (!ret)
			ipc->control = true;
		release_sock(sock->sk);
		return ret;
	}

	/* The security rules of the old router, of which there are none here */
	if (_IOC_TYPE(cmd) == IPC_ROUTER_IOCTL_MAGIC &&
	    _IOC_NR(cmd) == IPC_ROUTER_IOCTL_CONFIG_SEC_RULES_NR)
		return 0;

	return -ENOIOCTLCMD;
}

static const struct proto_ops msm_ipc_proto_ops = {
	.owner		= THIS_MODULE,
	.family		= AF_MSM_IPC,
	.release	= msm_ipc_release,
	.bind		= msm_ipc_bind,
	.connect	= sock_no_connect,
	.socketpair	= sock_no_socketpair,
	.accept		= sock_no_accept,
	.getname	= sock_no_getname,
	.poll		= msm_ipc_poll,
	.ioctl		= msm_ipc_ioctl,
	.listen		= sock_no_listen,
	.shutdown	= sock_no_shutdown,
	.sendmsg	= msm_ipc_sendmsg,
	.recvmsg	= msm_ipc_recvmsg,
	.mmap		= sock_no_mmap,
};

static struct proto msm_ipc_proto = {
	.name		= "MSM_IPC",
	.owner		= THIS_MODULE,
	.obj_size	= sizeof(struct msm_ipc_sock),
};

static int msm_ipc_create(struct net *net, struct socket *sock, int protocol,
			  int kern)
{
	struct msm_ipc_sock *ipc;
	struct sock *sk;
	int ret;

	if (!net_eq(net, &init_net))
		return -EAFNOSUPPORT;

	if (sock->type != SOCK_DGRAM)
		return -EPROTOTYPE;

	ret = msm_ipc_lookup_start();
	if (ret < 0)
		return ret;

	sk = sk_alloc(net, AF_MSM_IPC, GFP_KERNEL, &msm_ipc_proto, kern);
	if (!sk)
		return -ENOMEM;

	sock_init_data(sock, sk);
	sock->ops = &msm_ipc_proto_ops;
	ipc = msm_ipc_sk(sk);

	ret = sock_create_kern(net, AF_QIPCRTR, SOCK_DGRAM, PF_QIPCRTR,
			       &ipc->qrtr);
	if (ret < 0) {
		ipc->qrtr = NULL;
		sock_orphan(sk);
		sock->sk = NULL;
		sock_put(sk);
		return ret;
	}

	return 0;
}

static const struct net_proto_family msm_ipc_family = {
	.owner	= THIS_MODULE,
	.family	= AF_MSM_IPC,
	.create	= msm_ipc_create,
};

static int __init msm_ipc_init(void)
{
	int ret;

	INIT_WORK(&msm_ipc_lookup_work, msm_ipc_lookup_work_fn);

	ret = proto_register(&msm_ipc_proto, 1);
	if (ret)
		return ret;

	ret = sock_register(&msm_ipc_family);
	if (ret)
		proto_unregister(&msm_ipc_proto);

	return ret;
}
module_init(msm_ipc_init);

static void __exit msm_ipc_exit(void)
{
	struct msm_ipc_server *srv, *tmp;

	sock_unregister(AF_MSM_IPC);
	proto_unregister(&msm_ipc_proto);

	if (msm_ipc_lookup_sock) {
		struct sock *sk = msm_ipc_lookup_sock->sk;

		write_lock_bh(&sk->sk_callback_lock);
		sk->sk_data_ready = msm_ipc_lookup_no_data_ready;
		sk->sk_error_report = msm_ipc_lookup_no_data_ready;
		write_unlock_bh(&sk->sk_callback_lock);
		cancel_work_sync(&msm_ipc_lookup_work);
		sock_release(msm_ipc_lookup_sock);
	}

	list_for_each_entry_safe(srv, tmp, &msm_ipc_servers, list) {
		list_del(&srv->list);
		kfree(srv);
	}
}
module_exit(msm_ipc_exit);

MODULE_ALIAS_NETPROTO(AF_MSM_IPC);
MODULE_SOFTDEP("pre: qrtr");
MODULE_DESCRIPTION("IPC router sockets of the Qualcomm vendor kernels on QRTR");
MODULE_LICENSE("GPL");
